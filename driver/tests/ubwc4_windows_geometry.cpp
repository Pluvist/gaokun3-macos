// SPDX-License-Identifier: BSD-2-Clause-Patent
// Supplemental CPU check. The original host test is built and run independently.
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>
#include "fdl/freedreno_layout.h"
#include "a6xx_enums.xml.h"
#include "gpu/display/GaokunUbwc4Layout.h"

#ifdef NDEBUG
#error Assertions are required for the Mesa differential
#endif

// Exercise the complete producer, including conversion, padded input and partial blocks.
// Build the reference pixels from independent channel values, without the producer's swap helper.
static void checkPackedBo(const struct fd_dev_info *info, unsigned w, unsigned h) {
    using namespace gaokun::ubwc4;
    const auto g = computeRgb32Layout(w, h);
    assert(g.valid);
    fdl_image_params p{};
    p.format = PIPE_FORMAT_R8G8B8A8_UNORM;
    p.nr_samples = p.depth0 = p.mip_levels = p.array_size = 1;
    p.width0 = w;
    p.height0 = h;
    p.tile_mode = TILE6_3;
    p.ubwc = true;
    fdl_layout m{};
    assert(fdl6_layout_image(&m, info, &p, nullptr) && m.ubwc && m.cpp == 4);
    assert(m.size == g.totalBytes4K && m.ubwc_slices[0].size0 == g.flagBytes);
    assert(fdl_ubwc_offset(&m, 0, 0) == 0 && fdl_surface_offset(&m, 0, 0) == g.pixelOffset);
    assert(fdl_pitch(&m, 0) == g.pixelPitch && fdl_ubwc_pitch(&m, 0) == g.flagPitch);

    const unsigned stride = w + 7;
    std::vector<uint32_t> bgra(size_t(stride) * h, 0xdeadbeefU);
    std::vector<uint32_t> rgba(size_t(w) * h);
    for (unsigned y = 0; y < h; ++y) {
        for (unsigned x = 0; x < w; ++x) {
            const unsigned r = (x * 23 + y * 3 + 1) & 255;
            const unsigned g8 = (y * 31 + (x >> 8)) & 255;
            const unsigned b = (y * 17 + x * 11 + 9) & 255;
            const unsigned a = 128 + ((x ^ y) & 127);
            bgra[size_t(y) * stride + x] = (a << 24) | (r << 16) | (g8 << 8) | b;
            rgba[size_t(y) * w + x] = (a << 24) | (b << 16) | (g8 << 8) | r;
        }
    }
    const auto untouched = bgra;
    constexpr unsigned guard = 64;
    for (uint8_t hbb : {uint8_t(15), uint8_t(16)}) {
        Config local{hbb, 6U, true, true};
        fdl_ubwc_config cfg{hbb, 6U, FDL_MACROTILE_8_CHANNEL};
        std::vector<uint8_t> actual(m.size + 2 * guard, 0xa5);
        auto expected = actual;
        auto *bo = actual.data() + guard;
        // Rejection must leave the whole destination and both guard regions untouched.
        assert(!packLinearBgraToUbwcBo(bgra.data(), stride * 4, bo, g.totalBytes4K - 1, g, local));
        assert(actual == expected);
        assert(!packLinearBgraToUbwcBo(bgra.data(), w * 4 - 4, bo, g.totalBytes4K, g, local));
        assert(actual == expected);
        assert(!packLinearBgraToUbwcBo(bgra.data(), w * 4 + 1, bo, g.totalBytes4K, g, local));
        assert(actual == expected);

        // 0x1f is the Gaokun uncompressed flag contract, not a Mesa-generated flag.
        auto *reference = expected.data() + guard;
        std::fill_n(reference, m.size, 0);
        std::fill_n(reference, m.ubwc_slices[0].size0, 0x1f);
        fdl6_memcpy_linear_to_tiled(0, 0, w, h,
            reinterpret_cast<char *>(reference + fdl_surface_offset(&m, 0, 0)),
            reinterpret_cast<const char *>(rgba.data()), &m, 0, w * 4, &cfg);
        assert(packLinearBgraToUbwcBo(bgra.data(), stride * 4, bo, g.totalBytes4K, g, local));
        if (actual != expected) {
            auto diff = std::mismatch(actual.begin(), actual.end(), expected.begin());
            std::fprintf(stderr, "packed %ux%u HBB=%u pitch=%u first mismatch at BO%+td got=%02x want=%02x\n",
                         w, h, unsigned(hbb), stride * 4, diff.first - actual.begin() - guard,
                         unsigned(*diff.first), unsigned(*diff.second));
        }
        assert(actual == expected);
        assert(bgra == untouched);
        std::printf("PASS packed %ux%u HBB=%u inputPitch=%u pixelPitch=%u bytes=%u "
                    "diff=0 guards=ok invalid_writes=0\n",
                    w, h, unsigned(hbb), stride * 4, g.pixelPitch, g.totalBytes4K);
    }
}

int main() {
    using namespace gaokun::ubwc4;
    fd_dev_id id{};
    id.chip_id = 0x06090000;
    const auto *info = fd_dev_info_raw(&id);
    assert(info && info->chip == 6 && info->highest_bank_bit == 16);
    fd_dev_id missing{};
    assert(!fd_dev_info_raw(&missing));

    // 65280 is the largest 256-aligned pitch representable by the 16-bit descriptor.
    assert(!computeRgb32Layout(16321, 17).valid);
    assert(!computeRgb32Layout(15, 1).valid);
    assert(!computeRgb32Layout(16, 0).valid);
    checkPackedBo(info, 509, 35);   // both tails, two complete macrotile rows, HBB-sensitive
    checkPackedBo(info, 16, 1);     // no complete block, Mesa small-copy path
    checkPackedBo(info, 16320, 17); // maximum valid pixel pitch, one row in the last block

    const unsigned dims[][2] = {{2560, 1600}, {1600, 2560}, {1024, 724}, {3048, 2032}};
    for (auto &[w, h] : dims) {
        const auto g = computeRgb32Layout(w, h);
        assert(g.valid);
        fdl_image_params p{};
        p.format = PIPE_FORMAT_B8G8R8A8_UNORM;
        p.nr_samples = p.depth0 = p.mip_levels = p.array_size = 1;
        p.width0 = w;
        p.height0 = h;
        p.tile_mode = TILE6_3;
        p.ubwc = true;
        fdl_layout m{};
        assert(fdl6_layout_image(&m, info, &p, nullptr) && m.ubwc);
        assert(g.flagOffset == fdl_ubwc_offset(&m, 0, 0) && g.flagPitch == fdl_ubwc_pitch(&m, 0));
        assert(g.flagBytes == m.ubwc_slices[0].size0 && g.pixelOffset == fdl_surface_offset(&m, 0, 0));
        assert(g.pixelPitch == fdl_pitch(&m, 0) && g.pixelBytes == m.slices[0].size0);
        assert(g.totalBytes4K == m.size);
        std::vector<uint32_t> src(size_t(w) * h), decoded(src.size());
        for (size_t i = 0; i < src.size(); ++i)
            src[i] = uint32_t(i) * 0x9e3779b1U + 0x12345678U;
        for (uint8_t hbb : {uint8_t(15), uint8_t(16)}) {
            fdl_ubwc_config cfg{hbb, 6U, FDL_MACROTILE_8_CHANNEL};
            Config local{hbb, 6U, true, true};
            // Identical padding sentinel catches writes beyond a partial tile.
            std::vector<uint8_t> mesa(m.slices[0].size0, 0xa5), actual(g.pixelBytes, 0xa5);
            fdl6_memcpy_linear_to_tiled(0, 0, w, h, reinterpret_cast<char *>(mesa.data()),
                reinterpret_cast<const char *>(src.data()), &m, 0, w * 4, &cfg);
            assert(encodeTiledWords(src.data(), w * 4, actual.data(), g, local));
            assert(actual == mesa);
            std::fill(decoded.begin(), decoded.end(), 0U);
            fdl6_memcpy_tiled_to_linear(0, 0, w, h, reinterpret_cast<char *>(decoded.data()),
                reinterpret_cast<const char *>(actual.data()), &m, 0, w * 4, &cfg);
            assert(decoded == src);
            std::fill(decoded.begin(), decoded.end(), 0U);
            assert(decodeTiledWords(mesa.data(), decoded.data(), w * 4, g, local));
            assert(decoded == src);
            actual[0] ^= 1U;
            assert(actual != mesa);
            std::printf("PASS %ux%u HBB=%u flagPitch=%u flagBytes=%u pixelPitch=%u pixelBytes=%u "
                        "total=%llu diff=0 both_decoders=ok bit_flip=detected\n",
                        w, h, unsigned(hbb), fdl_ubwc_pitch(&m, 0), m.ubwc_slices[0].size0,
                        fdl_pitch(&m, 0), m.slices[0].size0, static_cast<unsigned long long>(m.size));
        }
    }
}
