// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "../board/gaokun3/native/Camera/CameraNv12.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <vector>

using namespace gkcam;
using Bytes = std::vector<uint8_t>;
#define REQUIRE(expr) do { if (!(expr)) { \
    std::fprintf(stderr, "line %d: %s\n", __LINE__, #expr); std::exit(1); \
} } while (false)

// Integration example. The caller has already checked linear full-range NV12.
// A null target means the consumer can hold the IFE mapping until release.
static bool prepareFrame(const uint8_t *base, size_t bytes, size_t w, size_t h,
                         size_t pitch, unsigned remainingDegrees, bool frontPreview,
                         bool mirrorEnabled, const Nv12Buffer *target, Nv12View &out) {
    const bool mirror = frontPreview && mirrorEnabled;
    if (!target && !remainingDegrees && !mirror)
        return nv12FromIfe(base, bytes, w, h, pitch, out);
    Nv12View src{};
    return target && nv12FromIfe(base, bytes, w, h, pitch, src) &&
           nv12Orient(src, remainingDegrees, mirror, target, out);
}

struct Pixel { uint8_t y, u, v; };
using Image = std::vector<Pixel>;
struct Op { unsigned degrees; bool mirror; };
constexpr Op ops[] = {{0, false}, {0, true}, {180, false}, {180, true}};

// Decode each luma position into a full YUV triple. Transform the expanded
// image using sequence operations, without any plane or byte-offset arithmetic.
static Image decode(Nv12View v) {
    Image image;
    image.reserve(v.width * v.height);
    for (size_t y = 0; y < v.height; ++y) {
        for (size_t x = 0; x < v.width; ++x) {
            const auto *pair = v.uv.data + y / 2 * v.uv.stride + 2 * (x / 2);
            image.push_back({v.y.data[y * v.y.stride + x], pair[0], pair[1]});
        }
    }
    return image;
}

static void transform(Image &image, size_t width, Op op) {
    if (op.degrees)
        std::reverse(image.begin(), image.end());
    if (op.mirror)
        for (auto row = image.begin(); row != image.end(); row += width)
            std::reverse(row, row + width);
}

static void compare(Nv12View actual, const Image &expected, const Nv12Buffer &dst) {
    REQUIRE(actual.width == dst.width && actual.height == dst.height);
    REQUIRE(actual.y.data == dst.y.data && actual.uv.data == dst.uv.data);
    REQUIRE(actual.y.stride == dst.y.stride && actual.uv.stride == dst.uv.stride);
    REQUIRE(actual.y.bytes == dst.y.bytes && actual.uv.bytes == dst.uv.bytes);
    const Image got = decode(actual);
    REQUIRE(got.size() == expected.size());
    for (size_t i = 0; i < got.size(); ++i) {
        REQUIRE(got[i].y == expected[i].y);
        REQUIRE(got[i].u == expected[i].u && got[i].v == expected[i].v);
    }
    for (auto plane : {dst.y, dst.uv})
        for (size_t i = 0; i < plane.bytes; ++i)
            if (i % plane.stride >= dst.width)
                REQUIRE(plane.data[i] == 0xcd);
}

static void compose(size_t w, size_t h, size_t padding) {
    const size_t pitch = w + padding;
    const size_t n = pitch * h + pitch * (h / 2 - 1) + w;
    Bytes input(n + 1);
    uint8_t *p = input.data() + 1;
    uint32_t state = 751;
    for (size_t i = 0; i < n; ++i) {
        state = 1664525u * state + 1013904223u;
        p[i] = static_cast<uint8_t>(state >> 24);
    }
    const Bytes original = input;
    Nv12View borrowed{};
    REQUIRE(prepareFrame(p, n, w, h, pitch, 0, false, true, nullptr, borrowed));
    REQUIRE(borrowed.y.data == p && borrowed.uv.data == p + pitch * h);
    REQUIRE(!prepareFrame(p, n, w, h, pitch, 0, true, true, nullptr, borrowed));
    REQUIRE(!prepareFrame(p, n, w, h, pitch, 180, false, false, nullptr, borrowed));
    const Image pixels = decode({w, h, {p, pitch, h * pitch},
                                 {p + h * pitch, pitch, n - h * pitch}});
    // End every allocation at its last active byte for ASan tail coverage.
    const size_t ys = w + 1, cs = w + 17;
    Bytes a((h - 1) * ys + w, 0xcd), b((h / 2 - 1) * cs + w, 0xcd);
    Bytes c(h * w, 0xcd), d(h * w / 2, 0xcd);
    Nv12Buffer first{w, h, {a.data(), ys, a.size()}, {b.data(), cs, b.size()}};
    Nv12Buffer second{w, h, {c.data(), w, c.size()}, {d.data(), w, d.size()}};
    for (Op one : ops) {
        Image expected = pixels;
        transform(expected, w, one);
        Nv12View intermediate{};
        REQUIRE(prepareFrame(p, n, w, h, pitch, one.degrees, true, one.mirror,
                             &first, intermediate));
        compare(intermediate, expected, first);
        const Bytes savedY = a, savedUV = b;
        for (Op two : ops) {
            Image twice = expected;
            transform(twice, w, two);
            auto out = intermediate;
            REQUIRE(nv12Orient(out, two.degrees, two.mirror, &second, out));
            compare(out, twice, second);
            REQUIRE(a == savedY && b == savedUV);
        }
    }
    REQUIRE(input == original);
}

// Model ownership one byte at a time, including pitch gaps. Exercise all
// positions in both directions, even one-byte overlaps and adjacent planes.
static size_t aliases() {
    constexpr size_t len = 96, sy = 24, sc = 48, ny = 17, nc = 5;
    Bytes bytes(len);
    for (size_t i = 0; i < len; ++i)
        bytes[i] = static_cast<uint8_t>(i + 1);
    const Bytes baseline = bytes;
    auto *p = bytes.data();
    const Nv12View src{2, 4, {p + sy, 5, ny}, {p + sc, 3, nc}};
    size_t accepted = 0, rejected = 0;
    for (Op op : ops) {
        Image expected = decode(src);
        transform(expected, 2, op);
        for (size_t y = 0; y <= len - ny; ++y) {
            for (size_t uv = 0; uv <= len - nc; ++uv) {
                bool used[len]{};
                auto claim = [&](size_t start, size_t count) {
                    for (size_t i = start; i < start + count; ++i) {
                        if (used[i])
                            return false;
                        used[i] = true;
                    }
                    return true;
                };
                const bool exact = y == sy && uv == sc && !op.degrees && !op.mirror;
                const bool disjoint = claim(sy, ny) && claim(sc, nc) && claim(y, ny) && claim(uv, nc);
                Nv12Buffer dst{2, 4, {p + y, 5, ny}, {p + uv, 3, nc}};
                Nv12View out{};
                const bool ok = nv12Orient(src, op.degrees, op.mirror, &dst, out);
                REQUIRE(ok == (exact || disjoint));
                if (!ok) {
                    ++rejected;
                    REQUIRE(bytes == baseline && !out.y.data && !out.uv.data);
                    continue;
                }
                ++accepted;
                Bytes wanted = baseline;
                for (size_t i = 0; i < expected.size(); ++i) {
                    wanted[y + i / 2 * 5 + i % 2] = expected[i].y;
                    if (i % 4 == 0) {
                        wanted[uv + i / 4 * 3] = expected[i].u;
                        wanted[uv + i / 4 * 3 + 1] = expected[i].v;
                    }
                }
                REQUIRE(bytes == wanted && out.y.data == p + y && out.uv.data == p + uv);
                std::copy(baseline.begin(), baseline.end(), bytes.begin());
            }
        }
    }
    std::printf("alias matrix: %zu accepted, %zu rejected\n", accepted, rejected);
    return accepted + rejected;
}

static void limits() {
    Bytes bytes(128, 0x57);
    auto *p = bytes.data();
    std::fill(p + 64, p + 128, 0x91);
    const Bytes before = bytes;
    Nv12View src{2, 4, {p, 13, 41}, {p + 41, 17, 19}}, out{};
    Nv12Buffer dst{2, 4, {p + 64, 13, 41}, {p + 105, 17, 19}};
    Nv12Buffer changed{2, 4, {p, 12, 41}, {p + 41, 17, 19}};
    REQUIRE(!nv12Orient(src, 0, false, &changed, src));
    REQUIRE(src.y.stride == 13 && src.uv.stride == 17);
    changed.y.stride = 13;
    changed.uv.stride = 16;
    REQUIRE(!nv12Orient(src, 0, false, &changed, src));
    REQUIRE(src.y.stride == 13 && src.uv.stride == 17);
    auto gap = dst;
    gap.uv = {p + 2, 2, 4}; // entirely inside the first Y row's padding
    REQUIRE(!nv12Orient(src, 180, true, &gap, out));
    REQUIRE(bytes == before && !out.y.data && !out.uv.data);
    for (bool uv : {false, true}) {
        auto v = src;
        auto d = dst;
        auto &s = uv ? v.uv : v.y;
        auto &t = uv ? d.uv : d.y;
        const size_t minimum = s.bytes;
        for (size_t n = 0; n < minimum; ++n) {
            s.bytes = t.bytes = n;
            REQUIRE(!nv12Orient(v, 180, false, &dst, out));
            REQUIRE(!nv12Orient(src, 0, true, &d, out));
            REQUIRE(bytes == before && !out.y.data && !out.uv.data);
        }
        s.bytes = UINTPTR_MAX - reinterpret_cast<uintptr_t>(s.data) + 1;
        t.bytes = UINTPTR_MAX - reinterpret_cast<uintptr_t>(t.data) + 1;
        REQUIRE(!nv12Orient(v, 0, false, nullptr, out));
        REQUIRE(!nv12Orient(src, 180, true, &d, out));
        s.bytes = t.bytes = minimum;
        s.stride = t.stride = SIZE_MAX / 2 + 1;
        REQUIRE(!nv12Orient(v, 0, false, nullptr, out));
        REQUIRE(!nv12Orient(src, 180, true, &d, out));
    }
    for (size_t n = 0; n < 67; ++n)
        REQUIRE(!nv12FromIfe(p, n, 2, 4, 13, out));
    REQUIRE(bytes == before && !out.y.data && !out.uv.data);
    REQUIRE(nv12FromIfe(p, 67, 2, 4, 13, out));
    REQUIRE(out.uv.data == p + 52 && out.uv.bytes == 15);
    // A one-row UV plane never steps its pitch, even at the maximum value.
    p[4] = 0;
    p[5] = 255;
    Nv12View narrow{2, 2, {p, 2, 4}, {p + 4, SIZE_MAX, 2}};
    Nv12Buffer target{2, 2, {p + 64, 2, 4}, {p + 68, SIZE_MAX, 2}};
    REQUIRE(nv12Orient(narrow, 180, false, &target, out));
    REQUIRE(p[68] == p[4] && p[69] == p[5]);
}

int main() {
    limits();
    REQUIRE(aliases() == 29440);
    size_t layouts = 0;
    for (size_t w : {2, 6, 14, 16, 18, 30, 32, 34, 62, 64, 66, 126, 128, 130,
                     254, 256, 258, 1918, 1922})
        for (size_t h : {2, 4, 10})
            for (size_t pad : {0, 1, 4093}) {
                compose(w, h, pad);
                ++layouts;
            }
    std::printf("PASS NV12 edges: %zu layouts, %zu compositions, tight tails and limits\n",
                layouts, layouts * 16);
}
