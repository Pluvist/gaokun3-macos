// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "Camera/CameraRaw.h"
#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstring>
#ifdef NDEBUG
#error "Host tests require assertions"
#endif
#include <cstdio>
#include <vector>

using namespace gkcam;

namespace {

constexpr uint8_t guard = 0xa5;

// Use distinct, exactly representable endpoints so clipping, adjacent
// intervals and lane swaps cannot hide behind sRGB rounding to 8 bits.
void transferLanes() {
    alignas(16) raw_detail::Transfer table;
    auto &code = table.code;
    // An odd multiplier permutes the residues modulo 8192.
    for (unsigned i = 0; i < 4099; ++i) code[i] = float((i * 2053u) & 8191u);
    for (unsigned i = 0; i < 4096; ++i) {
        const unsigned j = 4095 - i;
        raw_detail::Float4 x{(i & 1) ? -1.f : 0.f, (i + .25f) / 4096.f,
                             (j + .75f) / 4096.f, (i & 1) ? 1.f : 2.f};
        const float expected[] = {code[0], (3 * code[i] + code[i + 1]) / 4,
                                  (code[j] + 3 * code[j + 1]) / 4, code[4097]};
        for (unsigned shift = 0; shift < 4; ++shift) {
            const auto got = table(x);
            for (unsigned lane = 0; lane < 4; ++lane)
                assert(got[lane] == expected[(lane + shift) % 4]);
            x = __builtin_shufflevector(x, x, 1, 2, 3, 0);
        }
    }
}

// Exercise every high byte and every packed low byte in each lane. End
// exactly at the array bounds, with and without a trailing scalar group.
void unpackGroups() {
    alignas(16) uint8_t bytes[26];
    alignas(16) uint16_t samples[21]{};
    for (unsigned width : {8u, 12u, 16u, 20u}) {
        auto *src = bytes + sizeof(bytes) - width / 4 * 5;
        auto *dst = samples + 21 - width;
        dst[-1] = 0xffff;
        for (unsigned high = 0; high < 256; ++high) {
            for (unsigned low = 0; low < 256; ++low) {
                for (unsigned i = 0; i < width; i += 4) {
                    auto *p = src + i / 4 * 5;
                    for (unsigned j = 0; j < 4; ++j) p[j] = uint8_t(high + (i + j) * 37);
                    // Consecutive groups span all 65536 low-byte pairs. A
                    // fixed multiple-of-four delta would hide lane 0/4 swaps.
                    p[4] = uint8_t(low + (i / 4) * high);
                }
                for (int black : {0, 64, 1023}) {
                    raw_detail::unpack(src, width, black, dst);
                    assert(dst[-1] == 0xffff);
                    for (unsigned i = 0; i < width; ++i) {
                        const auto *p = src + i / 4 * 5;
                        const int value = 4 * p[i % 4] + ((p[4] >> (2 * (i % 4))) & 3);
                        assert(dst[i] == std::max(0, value - black));
                    }
                }
            }
        }
    }
}

struct Frame {
    bool rear;
    size_t w, h, stride, ys, us;
    std::vector<uint8_t> raw, y, uv;
    Raw10View src;
    Nv12Buffer dst;

    explicit Frame(bool back, size_t yPad = 13, size_t uvPad = 7)
        : rear(back), w(back ? 2104 : 1632), h(back ? 1560 : 1224),
          stride(back ? 2640 : 2048), ys(w + yPad), us(w + uvPad),
          raw(stride * h, guard), y(ys * h, guard), uv(us * (h / 2), guard),
          src{rear ? Sensor::Ov13b10 : Sensor::Hi846, RawPacking::Csi2Raw10,
              unsigned(rear), raw.data(), raw.size(), w, h, w * 5 / 4, stride, raw.size()},
          dst{w, h, {y.data(), ys, y.size() - yPad}, {uv.data(), us, uv.size() - uvPad}} {}

    unsigned color(size_t x, size_t row) const {
        constexpr unsigned gbrg[] = {1, 2, 0, 1}, grbg[] = {1, 0, 2, 1};
        return (rear ? grbg : gbrg)[2 * (row % 2) + x % 2];
    }
    template<class F> void fill(F value) {
        for (size_t j = 0; j < h; ++j) {
            uint8_t *p = raw.data() + j * stride;
            for (size_t x = 0; x < w; x += 4, p += 5) {
                const unsigned a = value(x, j), b = value(x+1, j);
                const unsigned c = value(x+2, j), d = value(x+3, j);
                p[0] = a / 4; p[1] = b / 4; p[2] = c / 4; p[3] = d / 4;
                p[4] = a % 4 + 4 * (b % 4) + 16 * (c % 4) + 64 * (d % 4);
            }
        }
    }
    void flat(unsigned r, unsigned g, unsigned b, int luma, int u, int v,
              const IspPlan *plan = nullptr) {
        const unsigned rgb[] = {r, g, b};
        fill([&](size_t x, size_t j) { return rgb[color(x, j)]; });
        assert(renderRaw10(src, dst, plan));
        for (size_t j = 0; j < h; ++j)
            for (size_t x = 0; x < ys; ++x)
                assert(y[j * ys + x] == (x < w ? luma : guard));
        for (size_t j = 0; j < h / 2; ++j)
            for (size_t x = 0; x < us; ++x)
                assert(uv[j * us + x] == (x < w ? (x % 2 ? v : u) : guard));
    }
};

// Compute the expected mosaic directly, independently of the packed buffer.
unsigned pattern(size_t x, size_t y) {
    return unsigned((x * 73 + y * 179 + (x ^ (y * 7)) * 23 + x * y * 31 + 61) % 1024);
}
int reflect(int x, int limit) {
    return x < 0 ? -x : x >= limit ? 2 * limit - 2 - x : x;
}
double srgb(double x) {
    x = std::clamp(x, 0., 1.);
    return 255 * (x <= 0.0031308 ? 12.92 * x : 1.055 * std::pow(x, 1. / 2.4) - 0.055);
}
struct Yuv { double y, u, v; };
template<class Sample>
Yuv reference(const Frame &f, int x, int y, const IspPlan *p, const Sample &sample) {
    // Separable [1 2 1] kernel on each sparse color plane, normalized by
    // that plane's actual weight (green at green sites is sampled directly).
    double sum[3]{}, weight[3]{};
    for (int j = -1; j <= 1; ++j) {
        for (int i = -1; i <= 1; ++i) {
            const int xx = reflect(x+i, int(f.w)), yy = reflect(y+j, int(f.h));
            const unsigned c = f.color(xx, yy);
            if ((i || j) && c == f.color(x, y)) continue;
            const double k = (2 - std::abs(i)) * (2 - std::abs(j));
            sum[c] += k * std::max(0, int(sample(xx, yy)) - 64);
            weight[c] += k;
        }
    }
    // Shadow mixing uses the local post-BLS green before WB, in RAW10 codes.
    const double green = sum[1] / weight[1];
    const double mix = p ? std::clamp((64 - green) / 32., 0., p->rawBlsQ9 / 512.) : 0.;
    double linear[3];
    for (unsigned i = 0; i < 3; ++i) {
        linear[i] = sum[i] / (weight[i] * 959);
        sum[i] *= (p ? p->gainQ7[i] / 128. : 1.) / (weight[i] * 959);
    }
    double rgb[3]{};
    for (unsigned i = 0; i < 3; ++i) {
        for (unsigned j = 0; j < 3; ++j)
            rgb[i] += sum[j] * (p ? p->ccmQ9[i*3+j] / 512. : double(i == j));
        rgb[i] = srgb((1 - mix) * rgb[i] + mix * linear[i]);
    }
    const double r = rgb[0], g = rgb[1], b = rgb[2];
    return {0.299*r + 0.587*g + 0.114*b,
            128 - 0.16873589165*r - 0.33126410835*g + 0.5*b,
            128 + 0.5*r - 0.41868758916*g - 0.08131241084*b};
}
struct Error {
    int checked = 0, largest = 0;
};
Error errors[3];
void check(unsigned channel, int actual, double expected) {
    const int error = std::abs(actual - std::clamp(int(std::round(expected)), 0, 255));
    assert(error <= 1);
    Error &e = errors[channel];
    e.largest = std::max(e.largest, error);
    ++e.checked;
}
template<class Sample>
void comparePixels(const Frame &f, Nv12Buffer dst, const IspPlan *p, const Sample &sample,
                   bool dense, bool rotate) {
    for (size_t y = 0; y < f.h; y += 2) {
        for (size_t x = 0; x < f.w; x += 2) {
            if (!dense && x && y && x+2 < f.w && y+2 < f.h && (x/2 + 23*y) % 97) continue;
            double u = 0, v = 0;
            for (unsigned i = 0; i < 4; ++i) {
                const size_t xx = x + i % 2, yy = y + i / 2;
                const Yuv t = reference(f, int(xx), int(yy), p, sample);
                const size_t dx = rotate ? f.w - 1 - xx : xx;
                const size_t dy = rotate ? f.h - 1 - yy : yy;
                check(0, dst.y.data[dy * dst.y.stride + dx], t.y);
                u += t.u; v += t.v;
            }
            const size_t pair = (rotate ? f.h / 2 - 1 - y / 2 : y / 2) * dst.uv.stride +
                                (rotate ? f.w - 2 - x : x);
            check(1, dst.uv.data[pair], u / 4);
            check(2, dst.uv.data[pair + 1], v / 4);
        }
    }
}

template<class Sample>
void compare(Frame &f, const IspPlan *p, const Sample &sample, bool dense = true) {
    f.fill(sample);
    const auto copy = f.raw;
    assert(renderRaw10(f.src, f.dst, p));
    assert(f.raw == copy);
    for (size_t row = 0; row < f.h; ++row)
        for (size_t x = f.w; x < f.ys; ++x)
            assert(f.y[row * f.ys + x] == guard);
    for (size_t row = 0; row < f.h / 2; ++row)
        for (size_t x = f.w; x < f.us; ++x)
            assert(f.uv[row * f.us + x] == guard);
    comparePixels(f, f.dst, p, sample, dense, false);
}

IspPlan planFor(Sensor sensor) {
    const IspStats stats{IspDomain::LinearAfterBlsBeforeWb, sensor, 512, 2500, 5000, 3000};
    const auto plan = optimizeIsp(sensor, &stats);
    assert(plan.kelvin);
    return plan;
}
void reject(Frame &f, IspPlan good) {
    const auto raw = f.raw, y = f.y, uv = f.uv;
    const auto rejectSrc = [&](Raw10View s) { assert(!renderRaw10(s, f.dst)); };
    const auto rejectDst = [&](Nv12Buffer d) { assert(!renderRaw10(f.src, d)); };
    const auto rejectPlan = [&](IspPlan p) { assert(!renderRaw10(f.src, f.dst, &p)); };
    auto s = f.src;
    for (Sensor id : {Sensor::None, Sensor::S5k4h7, Sensor::S5k3l6, Sensor(255),
                      f.rear ? Sensor::Hi846 : Sensor::Ov13b10}) {
        s.sensor = id;
        rejectSrc(s);
    }
    s = f.src; s.bayerOrder ^= 1; rejectSrc(s);
    s = f.src; s.bayerOrder = 256; rejectSrc(s);
    s = f.src; s.packing = RawPacking::Unknown; rejectSrc(s);
    s = f.src; s.packing = RawPacking(0x2c); rejectSrc(s);
    s = f.src; s.width = SIZE_MAX; rejectSrc(s);
    for (unsigned height : {0u, 1u, 2u}) {
        s = f.src; s.height = height; s.frameBytes = s.stride * height;
        rejectSrc(s);
    }
    s = f.src; --s.lineBytes; rejectSrc(s);
    s = f.src; s.stride = s.lineBytes; rejectSrc(s);
    s = f.src; --s.frameBytes; rejectSrc(s);
    s = f.src; --s.bytes; rejectSrc(s);
    s = f.src; s.bytes = SIZE_MAX; rejectSrc(s);
    s = f.src; s.data = nullptr; rejectSrc(s);
    auto d = f.dst;
    d.width -= 2; rejectDst(d);
    d = f.dst; --d.height; rejectDst(d);
    d = f.dst; d.y.bytes = d.y.stride; rejectDst(d);
    d = f.dst; d.uv.bytes = 2 * d.uv.stride; rejectDst(d);
    d = f.dst; --d.y.bytes; rejectDst(d);
    d = f.dst; --d.uv.bytes; rejectDst(d);
    d = f.dst; d.uv.stride = f.w - 1; rejectDst(d);
    d = f.dst; d.y.stride = SIZE_MAX; rejectDst(d);
    d = f.dst; d.y.data = nullptr; rejectDst(d);
    d = f.dst; d.uv.data = f.y.data() + 1; rejectDst(d);
    d = f.dst; d.y.data = f.raw.data(); rejectDst(d);
    d = f.dst; d.uv.data = f.raw.data() + 1; rejectDst(d);
    rejectPlan(planFor(f.rear ? Sensor::Hi846 : Sensor::Ov13b10));
    auto p = good; p.kelvin = 65535; rejectPlan(p);
    p = good; p.black14 = 0; rejectPlan(p);
    p = good; p.gainQ7[0] = 65535; rejectPlan(p);
    p = good; p.gainQ7[1] = 0; rejectPlan(p);
    p = good; p.ccmQ9[3] = -32768; rejectPlan(p);
    assert(f.raw == raw && f.y == y && f.uv == uv);
}

void charts(bool rear) {
    // Disjoint planes with unequal odd pitches, no required last-row padding.
    Frame f(rear, 131, 257);
    const IspStats stats{IspDomain::LinearAfterBlsBeforeWb, f.src.sensor,
                         64, 1024, 8192, 8192};
    const IspPlan upper = optimizeIsp(f.src.sensor, &stats);
    assert(upper.kelvin == 7500);
    // Pairs of complementary colors. Odd widths cross both Bayer phases,
    // chroma cells and 5-byte group boundaries.
    constexpr unsigned colors[][3] = {
        {1023,64,64}, {64,1023,1023}, {64,1023,64},
        {1023,64,1023}, {64,64,1023}, {1023,1023,64}
    };
    compare(f, nullptr, [&](size_t x, size_t y) {
        return colors[(x / 17) % 6][f.color(x, y)];
    });
    compare(f, &upper, [&](size_t x, size_t y) {
        return colors[((x + y) / 43 + (x + f.h - y) / 37) % 6][f.color(x, y)];
    });
    // Single- and double-row impulses, both parities and both vertical edges.
    compare(f, nullptr, [&](size_t, size_t y) {
        const unsigned i = unsigned(y % 24);
        return (i == 0 || i == 5 || i == 10 || i == 11 || i == 15 || i == 16 ||
                y == f.h-1) ? 1023u : 0u;
    });
    // Purely synthetic 1x/2x/4x exposure ramp. The sensor code saturates at
    // 1023 before packing. Exercise both uncorrected white and CCM clipping.
    const auto ramp = [](size_t x, size_t y) {
        const unsigned exposure = 1u << ((y / 32) % 3);
        return std::min(1023u, 64u + unsigned(x) * exposure);
    };
    compare(f, nullptr, ramp);
    for (size_t row = 0; row < f.h; ++row) {
        for (size_t x = 960; x < f.w; ++x)
            assert(f.y[row * f.ys + x] == 255);
        if (row % 2 == 0)
            for (size_t x = 960; x < f.w; ++x)
                assert(f.uv[(row / 2) * f.us + x] == 128);
    }
    compare(f, &upper, ramp);
}

// Keep the same RAW mapping and output allocations across both modes. Only
// the NV12 destination can be a window. The RAW contract is full-frame.
void switchFrames() {
    Frame front(false), back(true, 31, 31);
    std::vector<uint8_t> raw(1 + back.raw.size()), savedY[2], savedUV[2];
    const auto untouched = [](const uint8_t *a, const uint8_t *b) {
        assert(std::all_of(a, b, [](uint8_t v) { return v == guard; }));
    };
    for (unsigned n = 0; n < 8; ++n) {
        const unsigned shot = n % 6, mode = shot % 3; // BLS, CCM, shadow mix
        const bool rear = shot % 2, rotate = rear != (mode == 2);
        Frame &f = rear ? back : front;
        const Frame &other = rear ? front : back;
        const auto sample = [&](size_t x, size_t y) {
            // Independent edge values expose clamping instead of reflection.
            if (x < 3 || y < 3 || x + 3 >= f.w || y + 3 >= f.h)
                return pattern(x + 7 * shot, y + 11 * shot);
            // Odd block boundaries walk across RAW groups and 2x2 chroma.
            // Include green sites below, inside and above the shadow fade.
            constexpr unsigned colors[][3] = {
                {1023, 63, 65}, {67, 96, 1021}, {84, 113, 171},
                {102, 127, 57}, {64, 1023, 71}, {1013, 128, 997}
            };
            return colors[(x / 13 + y / 17 + shot) % 6][f.color(x, y)];
        };
        std::fill(f.raw.begin(), f.raw.end(), n < 6 ? guard : uint8_t(~guard));
        f.fill(sample);
        auto *mapped = raw.data() + 1;
        std::copy(f.raw.begin(), f.raw.end(), mapped);
        auto s = f.src;
        s.data = mapped;
        // End the last packed group at the allocation boundary under ASan.
        std::vector<uint8_t> line(1 + s.lineBytes);
        std::copy_n(s.data + (f.h - 1) * s.stride, s.lineBytes, line.data() + 1);
        std::vector<uint16_t> unpacked(f.w);
        raw_detail::unpack(line.data() + 1, f.w, 64, unpacked.data());
        for (size_t x = 0; x < f.w; ++x)
            assert(unpacked[x] == std::max(0, int(sample(x, f.h - 1)) - 64));

        // Even crop origin on an odd-addressed canvas, odd pitches and
        // exactly enough declared capacity for the last active pixel.
        const size_t left = 2 + 2 * mode, top = rear ? 4 : 2;
        auto window = [&](std::vector<uint8_t> &plane, size_t pitch, size_t div) {
            std::fill(plane.begin(), plane.end(), guard);
            const size_t off = 1 + top / div * pitch + left;
            const size_t bytes = (f.h / div - 1) * pitch + f.w;
            assert(off + bytes <= plane.size());
            return Nv12Plane<uint8_t>{plane.data() + off, pitch, bytes};
        };
        Nv12Buffer dst{f.w, f.h, window(back.y, f.w + 11 + 2 * mode, 1),
                       window(back.uv, f.w + 19 - 2 * mode, 2)};
        auto bad = s;
        bad.stride = other.stride;
        bad.frameBytes = bad.stride * bad.height;
        bad.bytes = raw.size() - 1;
        assert(!renderRaw10(bad, dst));
        bad = s;
        bad.bayerOrder = other.src.bayerOrder;
        assert(!renderRaw10(bad, dst));
        bad = s;
        auto cropped = dst;
        bad.width -= 8;
        cropped.width = bad.width;
        bad.lineBytes = bad.width * 5 / 4;
        bad.stride = (bad.lineBytes + 15) & ~size_t(15);
        bad.frameBytes = bad.stride * bad.height;
        assert(!renderRaw10(bad, cropped));
        auto stale = planFor(other.src.sensor);
        assert(!renderRaw10(s, dst, &stale, rotate));
        untouched(back.y.data(), back.y.data() + back.y.size());
        untouched(back.uv.data(), back.uv.data() + back.uv.size());

        auto plan = planFor(s.sensor);
        if (mode == 2) {
            const IspStats cool{IspDomain::LinearAfterBlsBeforeWb, s.sensor, 64, 1024, 8192, 8192};
            const auto alternate = optimizeIsp(s.sensor, &cool);
            assert(alternate.kelvin && alternate.kelvin != plan.kelvin);
            plan = alternate;
            plan.rawBlsQ9 = 383;
        }
        const auto *p = mode ? &plan : nullptr;
        auto borders = [&](const std::vector<uint8_t> &storage, Nv12Plane<uint8_t> plane,
                           size_t rows) {
            untouched(storage.data(), plane.data);
            for (size_t row = 1; row < rows; ++row) {
                const auto *next = plane.data + row * plane.stride;
                untouched(next - plane.stride + f.w, next);
            }
            untouched(plane.data + plane.bytes, storage.data() + storage.size());
        };
        auto draw = [&](const auto &values) {
            assert(renderRaw10(s, dst, p, rotate));
            assert(std::equal(f.raw.begin(), f.raw.end(), s.data));
            borders(back.y, dst.y, f.h);
            borders(back.uv, dst.uv, f.h / 2);
            if (n < 6) comparePixels(f, dst, p, values, true, rotate);
        };
        draw(sample);
        if (mode == 2) {
            // Consecutive frames reuse the same plan, RAW and NV12 addresses.
            // First change only the shadow cap, then only the packed low bits
            // of the last four samples in each row. Do not clear either plane.
            plan.rawBlsQ9 = 511;
            draw(sample);
            auto y = back.y, uv = back.uv;
            for (size_t row = 0; row < f.h; ++row)
                mapped[row * s.stride + s.lineBytes - 1] ^= 0xff;
            auto tail = [&](size_t x, size_t y) {
                return sample(x, y) ^ (x >= f.w - 4 ? 3u : 0u);
            };
            f.fill(tail);
            draw(tail);
            // A one-pixel interpolation radius reaches five Y columns,
            // rounded to three complete chroma pairs. Elsewhere require
            // byte identity, including changes within the scalar tolerance.
            auto local = [&](const auto &old, const auto &now, Nv12Plane<uint8_t> plane,
                             size_t rows, size_t affected) {
                assert(old != now);
                size_t off = size_t(plane.data - now.data()) + (rotate ? affected : 0);
                for (size_t row = 0; row < rows; ++row, off += plane.stride)
                    assert(!std::memcmp(old.data() + off, now.data() + off, f.w - affected));
            };
            local(y, back.y, dst.y, f.h, 5);
            local(uv, back.uv, dst.uv, f.h / 2, 6);
            y = back.y;
            uv = back.uv;
            plan.rawBlsQ9 = 512;
            assert(!renderRaw10(s, dst, p, rotate));
            assert(back.y == y && back.uv == uv);
            assert(std::equal(f.raw.begin(), f.raw.end(), s.data));
        }
        // Replay the first two images after both shadow bursts. Changing
        // only RAW padding must preserve every output byte.
        if (n < 2) {
            savedY[n] = back.y;
            savedUV[n] = back.uv;
        } else if (n >= 6) {
            assert(back.y == savedY[shot] && back.uv == savedUV[shot]);
        }
    }
}

void benchmark(bool rear, bool corrected) {
    using Clock = std::chrono::steady_clock;
    Frame f(rear);
    f.fill(pattern);
    const auto plan = planFor(f.src.sensor);
    const auto render = [&] { return renderRaw10(f.src, f.dst, corrected ? &plan : nullptr); };
    for (unsigned n = 0; n < 3; ++n) assert(render());
    constexpr unsigned count = 20;
    unsigned checksum = 0;
    const auto start = Clock::now();
    for (unsigned n = 0; n < count; ++n) {
        assert(render());
        checksum += f.y[n * f.ys + n] + f.uv[n * f.us + n];
    }
    const double seconds = std::chrono::duration<double>(Clock::now() - start).count();
    std::printf("%zux%zu %s 20 frames %.3f ms/frame %.2f fps %.2f MP/s checksum %u\n",
                f.w, f.h, corrected ? "WB+CCM" : "BLS", 1000 * seconds / count,
                count / seconds, f.w * f.h * count / (1e6 * seconds), checksum);
}

} // namespace

int main(int argc, char **argv) {
    if (argc == 2 && std::strcmp(argv[1], "--bench") == 0) {
        for (bool rear : {false, true})
            for (bool corrected : {false, true}) benchmark(rear, corrected);
        return 0;
    }
    if (argc != 1) return 2;
    transferLanes();
    unpackGroups();
    switchFrames();
    const uint8_t packed[] = {0, 16, 129, 255, 0xe4};
    uint16_t values[4];
    raw_detail::unpack(packed, 4, 0, values);
    assert(values[0] == 0 && values[1] == 65 && values[2] == 518 && values[3] == 1023);
    for (bool rear : {false, true}) {
        Frame f(rear);
        auto plan = planFor(f.src.sensor);
        reject(f, plan);
        const auto &profile = isp_detail::profiles[unsigned(f.src.sensor) - 1];
        bool low = false, high = false;
        for (unsigned r = 1; r <= 8191; ++r) {
            const IspStats s{IspDomain::LinearAfterBlsBeforeWb, f.src.sensor, 30,
                             uint16_t(r), 4096, uint16_t(8192 - r)};
            const IspPlan p = optimizeIsp(f.src.sensor, &s);
            assert(raw_detail::calibrated(profile, p));
            low |= p.kelvin == 2300;
            high |= p.kelvin == 7500;
        }
        assert(low && high);
        f.flat(0, 0, 0, 0, 128, 128);
        f.flat(64, 64, 64, 0, 128, 128);
        f.flat(0, 63, 64, 0, 128, 128);
        f.flat(65, 65, 65, 3, 128, 128);
        f.flat(1023, 1023, 1023, 255, 128, 128);
        f.flat(1023, 64, 64, 76, 85, 255);
        f.flat(64, 1023, 64, 150, 44, 21);
        f.flat(64, 64, 1023, 29, 255, 107);
        compare(f, nullptr, pattern, false);
        compare(f, &plan, pattern, false);
        charts(rear);
        plan.kelvin = 0;
        f.flat(544, 544, 544, 188, 128, 128, &plan);
    }
    for (unsigned i = 0; i < 3; ++i)
        std::printf("RAW10 host PASS %c: %d reference components, largest difference %d LSB\n",
                    "YUV"[i], errors[i].checked, errors[i].largest);
}
