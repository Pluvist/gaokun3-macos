// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "../board/gaokun3/native/Camera/CameraNv12.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <vector>
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

using namespace gkcam;
using Bytes = std::vector<uint8_t>;

#define CHECK(expr) do { if (!(expr)) { \
    std::fprintf(stderr, "line %d failed: %s\n", __LINE__, #expr); \
    std::exit(1); \
} } while (false)

static bool equalView(Nv12View a, Nv12View b) {
    return a.width == b.width && a.height == b.height &&
           a.y.data == b.y.data && a.y.stride == b.y.stride && a.y.bytes == b.y.bytes &&
           a.uv.data == b.uv.data && a.uv.stride == b.uv.stride && a.uv.bytes == b.uv.bytes;
}

static size_t extent(size_t width, size_t height, size_t stride) {
    return (height - 1) * stride + width;
}

// Reference scatters each source sample to its output position, in sample
// coordinates. The production path gathers from byte offsets.
static void reference(Nv12Plane<const uint8_t> src, uint8_t *dst, size_t pitch,
                      size_t columns, size_t rows, size_t unit, unsigned angle, bool mirror) {
    for (size_t y = 0; y < rows; ++y) {
        for (size_t x = 0; x < columns; ++x) {
            size_t dx = x, dy = y;
            if (angle == 180) {
                dx = columns - 1 - dx;
                dy = rows - 1 - dy;
            }
            if (mirror)
                dx = columns - 1 - dx;
            for (size_t c = 0; c < unit; ++c)
                dst[dy * pitch + dx * unit + c] = src.data[y * src.stride + x * unit + c];
        }
    }
}

static void pixels(size_t w, size_t h, size_t pad) {
    const size_t pitch = w + pad, yp = w + 7, cp = w + 13;
    const size_t offset = pitch * h, bytes = offset + extent(w, h / 2, pitch);
    Bytes src(bytes + 1, 0xb3); // unaligned base, no spare byte after the final UV
    uint8_t *p = src.data() + 1;
    for (size_t i = 0; i < bytes; ++i)
        p[i] = static_cast<uint8_t>(i * 73 + (i / pitch) * 53);
    p[0] = 0;
    p[1] = 255;
    p[offset] = 255;
    p[offset + 1] = 0;
    const Bytes original = src;
    Nv12View view{}, out{};
    CHECK(nv12FromIfe(p, bytes, w, h, pitch, view));
    CHECK(equalView(view, {w, h, {p, pitch, offset}, {p + offset, pitch, bytes - offset}}));
    CHECK(nv12Orient(view, 0, false, nullptr, out) && equalView(out, view));
    Nv12Buffer same{w, h, {p, pitch, offset}, {p + offset, pitch, bytes - offset}};
    CHECK(nv12Orient(view, 0, false, &same, out) && equalView(out, view));

    const size_t yBytes = extent(w, h, yp), cBytes = extent(w, h / 2, cp);
    for (unsigned angle : {0u, 180u}) {
        for (bool mirror : {false, true}) {
            Bytes y(yBytes + 19, 0x9b), uv(cBytes + 23, 0x4a);
            Bytes expectedY = y, expectedUV = uv;
            Nv12Buffer dst{w, h, {y.data() + 3, yp, yBytes}, {uv.data() + 5, cp, cBytes}};
            reference(view.y, expectedY.data() + 3, yp, w, h, 1, angle, mirror);
            reference(view.uv, expectedUV.data() + 5, cp, w / 2, h / 2, 2, angle, mirror);
            CHECK(nv12Orient(view, angle, mirror, &dst, out));
            CHECK(equalView(out, {w, h, {dst.y.data, yp, yBytes}, {dst.uv.data, cp, cBytes}}));
            CHECK(y == expectedY && uv == expectedUV && src == original);
        }
    }
    // Round trip from the independently pitched output into tight planes.
    Bytes tight(w * h * 3 / 2);
    Nv12Buffer packed{w, h, {tight.data(), w, w * h},
                      {tight.data() + w * h, w, w * h / 2}};
    Bytes a(yBytes), b(cBytes);
    Nv12Buffer separate{w, h, {a.data(), yp, yBytes}, {b.data(), cp, cBytes}};
    CHECK(nv12Orient(view, 180, false, &separate, out));
    CHECK(nv12Orient(out, 180, false, &packed, out));
    for (size_t r = 0; r < h + h / 2; ++r)
        CHECK(!std::memcmp(p + r * pitch, tight.data() + r * w, w));
}

static void invalid() {
    Bytes storage(192);
    for (size_t i = 0; i < storage.size(); ++i)
        storage[i] = static_cast<uint8_t>(i);
    const Bytes snapshot = storage;
    auto *p = storage.data();
    Nv12View src{4, 4, {p, 6, 22}, {p + 24, 6, 10}};
    Nv12Buffer dst{4, 4, {p + 64, 9, 31}, {p + 128, 8, 12}};
    const Nv12View marker{2, 2, {p + 160, 2, 4}, {p + 164, 2, 2}};
    Nv12View out = marker;
    auto badMap = [&](const uint8_t *data, size_t bytes, size_t w, size_t h, size_t pitch) {
        CHECK(!nv12FromIfe(data, bytes, w, h, pitch, out) && equalView(out, marker));
    };
    badMap(nullptr, 34, 4, 4, 6);
    badMap(p, 33, 4, 4, 6);
    badMap(p, 24, 4, 4, 6);
    badMap(p, 34, 0, 4, 6);
    badMap(p, 34, 4, 0, 6);
    badMap(p, 34, 3, 4, 6);
    badMap(p, 34, 4, 3, 6);
    badMap(p, 34, 4, 4, 3);
    badMap(p, 34, 4, 4, 0);
    badMap(p, SIZE_MAX, 4, 4, SIZE_MAX / 2 + 1);
    badMap(p, SIZE_MAX, 4, 4, 6);
    badMap(p, 34, 4, SIZE_MAX - 1, 6);
    auto reject = [&](Nv12View v, const Nv12Buffer *d, unsigned angle = 0, bool mirror = false) {
        CHECK(!nv12Orient(v, angle, mirror, d, out));
        CHECK(equalView(out, marker) && storage == snapshot);
    };
    reject(src, nullptr, 180);
    reject(src, nullptr, 0, true);
    reject(src, &dst, 90);
    reject(src, &dst, 270);
    reject(src, &dst, 360);
    for (size_t n : {0u, 1u, 3u}) {
        auto v = src;
        v.width = n;
        reject(v, nullptr);
        v = src;
        v.height = n;
        reject(v, nullptr);
    }
    for (bool chroma : {false, true}) {
        auto v = src;
        auto &s = chroma ? v.uv : v.y;
        --s.bytes;
        reject(v, nullptr);
        s.bytes = SIZE_MAX;
        reject(v, nullptr);
        s.bytes = 32;
        s.stride = SIZE_MAX;
        reject(v, nullptr);
        s.stride = 3;
        reject(v, nullptr);
        s.stride = 6;
        s.data = nullptr;
        reject(v, nullptr);
        auto d = dst;
        auto &plane = chroma ? d.uv : d.y;
        --plane.bytes;
        reject(src, &d);
        ++plane.bytes;
        plane.data = nullptr;
        reject(src, &d);
        for (size_t start : {0u, 1u, 21u, 24u, 33u}) {
            plane.data = p + start;
            reject(src, &d);
        }
        plane.stride = 3;
        plane.data = p + 96;
        reject(src, &d);
    }
    auto v = src;
    v.uv.data = p + 21;
    reject(v, nullptr);
    auto d = dst;
    d.uv.data = d.y.data + 30;
    reject(src, &d);
    d = dst;
    d.width = 2;
    reject(src, &d);
    d = dst;
    d.height = 2;
    reject(src, &d);
    Nv12Buffer same{4, 4, {p, 6, 22}, {p + 24, 6, 10}};
    reject(src, &same, 180);
    reject(src, &same, 0, true);
    same.uv = dst.uv;
    reject(src, &same);
}

static double cpuSeconds() {
#ifdef _WIN32
    FILETIME start, end, kernel, user;
    CHECK(GetThreadTimes(GetCurrentThread(), &start, &end, &kernel, &user));
    auto ticks = [](FILETIME t) { return (uint64_t(t.dwHighDateTime) << 32) | t.dwLowDateTime; };
    return (ticks(kernel) + ticks(user)) * 1e-7;
#else
    return double(std::clock()) / CLOCKS_PER_SEC;
#endif
}

static void benchmark(size_t w, size_t h) {
    const size_t pitch = w + 64, yBytes = pitch * h;
    Bytes input(yBytes + yBytes / 2, 0x35), output(input.size());
    Nv12View src{}, result{};
    CHECK(nv12FromIfe(input.data(), input.size(), w, h, pitch, src));
    Nv12Buffer dst{w, h, {output.data(), pitch, yBytes},
                   {output.data() + yBytes, pitch, yBytes / 2}};
    auto *volatile run = &nv12Orient; // keep every call visible to the optimizer
    using Clock = std::chrono::steady_clock;
    auto measure = [&](const char *name, unsigned angle, bool mirror, const Nv12Buffer *target) {
        CHECK(run(src, angle, mirror, target, result));
        const size_t batch = target ? 128 : 1000000;
        size_t n = 0;
        double wall;
        const double cpu = cpuSeconds();
        const auto start = Clock::now();
        do {
            for (size_t i = 0; i < batch; ++i)
                CHECK(run(src, angle, mirror, target, result));
            n += batch;
            wall = std::chrono::duration<double>(Clock::now() - start).count();
        } while (wall < 0.4); // span multiple Windows thread-time ticks
        const double used = cpuSeconds() - cpu;
        std::printf("%zux%zu %-10s n=%zu cpu=%.3f us/frame wall=%.3f us/frame\n",
                    w, h, name, n, used * 1e6 / n, wall * 1e6 / n);
    };
    measure("borrow", 0, false, nullptr);
    measure("copy", 0, false, &dst);
    measure("mirror", 0, true, &dst);
    measure("rotate", 180, false, &dst);
    measure("rot+mirror", 180, true, &dst);
}

int main(int argc, char **argv) {
    invalid();
    for (size_t w = 2; w <= 66; w += 2)
        for (size_t h = 2; h <= 18; h += 2)
            pixels(w, h, (w + h) % 7);
    pixels(1280, 720, 64);
    pixels(1920, 1080, 128);
    pixels(4208, 3120, 16);
    std::puts("PASS NV12: 300 layouts, 4 orientations, round trips, bounds and overlap");
    if (argc == 2 && !std::strcmp(argv[1], "--bench")) {
        benchmark(1280, 720);
        benchmark(1920, 1080);
    }
}
