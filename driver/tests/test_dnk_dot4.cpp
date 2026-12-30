// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "../tools/npu/DnkDot4.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

namespace {
using namespace dnk;
struct Tile {
    alignas(kBytes) int8_t a[kBytes], b[kBytes];
    alignas(kBytes) uint8_t before[kBytes];
    alignas(kBytes) int32_t out[kLanes];
    uint8_t after[kBytes];
};

unsigned tiles = 0;
double maxError = 0;
int64_t maxLsb = 0;

// Arithmetic model only. Unpack each byte of a little-endian vector lane
// independently of the C++ signed input type and scalar implementation.
int modelDot(const int8_t *a, const int8_t *b) {
    uint32_t x, y;
    memcpy(&x, a, sizeof x);
    memcpy(&y, b, sizeof y);
    int result = 0;
    for (unsigned shift = 0; shift < 32; shift += 8) {
        auto sx = [shift](uint32_t w) { return int(((w >> shift) & 255) ^ 128) - 128; };
        result += sx(x) * sx(y);
    }
    return result;
}

void check(Tile &t) {
    assert(validTile(t.a, sizeof t.a, t.b, sizeof t.b, t.out, sizeof t.out));
    int64_t oracle[kLanes] = {};
    for (unsigned j = kBytes; j-- > 0;)
        oracle[j / 4] += int64_t(t.a[j]) * t.b[j];
    for (auto &v : t.out)
        v = INT32_MAX;
    memset(t.before, 0x5a, sizeof t.before);
    memset(t.after, 0xa5, sizeof t.after);
    dnk_cpu_test_dot4(t.a, t.b, t.out);
    for (auto v : t.before) assert(v == 0x5a);
    for (auto v : t.after) assert(v == 0xa5);
    for (unsigned i = 0; i < kLanes; ++i) {
        // Exact binary64 CPU reference: Q1.7 inputs and 14 fractional output bits.
        const auto *a = t.a + 4 * i;
        const auto *b = t.b + 4 * i;
        double fp = 0;
        for (unsigned j = 0; j < 4; ++j)
            fp += (double(a[j]) / 128.0) * (double(b[j]) / 128.0);
        const double error = __builtin_fabs(double(t.out[i]) / 16384.0 - fp);
        const int64_t delta = int64_t(t.out[i]) - oracle[i];
        const int64_t lsb = delta < 0 ? -delta : delta;
        if (error > maxError) maxError = error;
        if (lsb > maxLsb) maxLsb = lsb;
        assert(oracle[i] >= -65024 && oracle[i] <= 65536);
        assert(modelDot(a, b) == oracle[i] && error == 0 && lsb == 0);
    }
    ++tiles;
}

void checkEdges() {
    Tile t{};
    // Exhaust the 4^8 combinations of four edge values in each dot.
    constexpr int8_t edges[] = {-128, -1, 0, 127};
    for (unsigned base = 0; base < 65536; base += kLanes) {
        for (unsigned i = 0; i < kLanes; ++i) {
            unsigned n = base + i;
            for (unsigned j = 0; j < 4; ++j, n >>= 4) {
                t.a[4 * i + j] = edges[n & 3];
                t.b[4 * i + j] = edges[(n >> 2) & 3];
            }
        }
        check(t);
    }
    for (unsigned k = 0; k < kBytes; ++k) {
        memset(t.a, 0, kBytes);
        memset(t.b, 0, kBytes);
        t.a[k] = -128;
        t.b[k] = 127;
        check(t);
        assert(t.out[k / 4] == -16256);
    }
    for (auto &v : t.a) v = -128;
    for (auto &v : t.b) v = -128;
    check(t);
    const int64_t peak = t.out[0];
    assert(peak == 65536 && peak > UINT16_MAX);
    assert(32767 * peak <= INT32_MAX && 32768 * peak > INT32_MAX);
    for (auto &v : t.b) v = 127;
    check(t);
    const int64_t low = t.out[0];
    assert(low == -65024 && low < INT16_MIN);
    const int64_t count = int64_t(INT32_MIN) / low;
    assert(count * low >= INT32_MIN && (count + 1) * low < INT32_MIN);
    // No cross-tile accumulator is offered. A long reduction is not a tile.
    assert(!validTile(t.a, 32768 * 4, t.b, 32768 * 4, t.out, 128));
}

void checkContract(Tile &t) {
    Caps caps{449, true, 68, 68, 128, true};
    for (int hvx = 0; hvx <= 1; ++hvx) {
        auto d = describe(hvx);
        const auto accept = hvx ? Variant::Hvx128 : Variant::Scalar;
        assert(select(caps, d.bytes, sizeof d) == accept);
        assert(select(caps, nullptr, sizeof d) == Variant::Reject);
        assert(select(caps, d.bytes, sizeof d - 1) == Variant::Reject);
        assert(select(caps, d.bytes, sizeof d + 1) == Variant::Reject);
        for (auto &byte : d.bytes) {
            for (unsigned bit = 1; bit < 256; bit <<= 1) {
                byte ^= bit;
                assert(select(caps, d.bytes, sizeof d) == Variant::Reject);
                byte ^= bit;
            }
        }
        auto rejected = [&](Caps bad) {
            return select(bad, d.bytes, sizeof d) == Variant::Reject;
        };
        assert(rejected({}));
        assert(rejected({0, true, 68, 68, 128, true}));
        assert(rejected({30, true, 68, 68, 128, true}));
        assert(rejected({449, true, 0x68, 68, 128, true}));
        assert(rejected({449, true, 65, 65, 128, true}));
        assert(rejected({449, true, 69, 68, 128, true}));
        assert(rejected({449, false, 68, 68, 128, true}));
        assert(rejected({449, true, 73, 73, 128, true}));
        assert(rejected({449, true, 68, 73, 128, true}) == bool(hvx));
        assert(rejected({449, true, 68, 68, 64, true}) == bool(hvx));
        assert(rejected({449, true, 68, 68, 128, false}) == bool(hvx));
        assert(rejected({449, true, 68, 0, 0, false}) == bool(hvx));
        d.bytes[4] = 2;
        assert(rejected(caps));
        d = describe(hvx);
        d.bytes[6] = 0x68; // ELF e_flags is not the decimal architecture value.
        assert(rejected(caps));
        d.bytes[6] = 73;
        assert(rejected(caps));
    }
    assert(validTile(t.a, 128, t.a, 128, t.out, 128));
    assert(!validTile(nullptr, 128, t.b, 128, t.out, 128));
    assert(!validTile(t.a, 128, t.b, 128, nullptr, 128));
    assert(!validTile(t.a, 128, nullptr, 128, t.out, 128));
    constexpr size_t invalid[] = {0, 1, 32, 64, 127, 129, 256, SIZE_MAX};
    for (size_t n : invalid) {
        assert(!validTile(t.a, n, t.b, 128, t.out, 128));
        assert(!validTile(t.a, 128, t.b, n, t.out, 128));
        assert(!validTile(t.a, 128, t.b, 128, t.out, n));
    }
    for (unsigned i = 1; i < kBytes; ++i) {
        assert(!validTile(t.a + i, 128, t.b, 128, t.out, 128));
        assert(!validTile(t.a, 128, t.b + i, 128, t.out, 128));
        if (i < kLanes)
            assert(!validTile(t.a, 128, t.b, 128, t.out + i, 128));
    }
    assert(!validTile(t.a, 128, t.b, 128, reinterpret_cast<int32_t *>(t.a), 128));
    assert(!validTile(t.a, 128, t.b, 128, reinterpret_cast<int32_t *>(t.b), 128));
}
} // namespace

int main() {
    Tile t{};
    checkContract(t);
    checkEdges();
    check(t);
    // All 65,536 signed input pairs repeated over an entire tile.
    for (int a = -128; a <= 127; ++a) {
        for (int b = -128; b <= 127; ++b) {
            for (auto &v : t.a) v = int8_t(a);
            for (auto &v : t.b) v = int8_t(b);
            check(t);
        }
    }
    uint32_t state = 0x8280;
    auto sample = [&]() {
        state = state * 1664525u + 1013904223u;
        return int8_t(int(state >> 24) - 128);
    };
    for (unsigned n = 0; n < 4096; ++n) {
        for (auto &v : t.a) v = sample();
        for (auto &v : t.b) v = sample();
        check(t);
    }
    assert(tiles == 71811);
    printf("CPU only: %u tiles, %u lanes, max error %g, max LSB %lld; "
           "packed arithmetic model and rejection tests passed\n",
           tiles, tiles * kLanes, maxError, static_cast<long long>(maxLsb));
}
