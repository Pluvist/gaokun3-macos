// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef GKCAM_CAMERA_RAW_H
#define GKCAM_CAMERA_RAW_H

#include "CameraIsp.h"
#include "CameraNv12.h"

namespace gkcam {

// Snapshot of a completed, coherent frame. The caller owns the mapping,
// verifies stream identity/lifetime and labels the actual CSI-2 payload.
// bayerOrder follows GaokunCamControl (0 GBRG, 1 GRBG). Sizes are bytes.
enum class RawPacking : uint8_t { Unknown, Csi2Raw10 = 0x2b };
struct Raw10View {
    Sensor sensor;
    RawPacking packing;
    uint32_t bayerOrder;
    const uint8_t *data;
    size_t bytes, width, height, lineBytes, stride, frameBytes;
};

namespace raw_detail {

// Only the two RDI streams published by GaokunCamera.cpp. Other modes in
// CameraSensor.h do not establish either packing or Bayer phase here.
inline bool valid(Raw10View s, Nv12Buffer d) {
    using namespace nv12_detail;
    const bool rear = s.sensor == Sensor::Ov13b10;
    if ((!rear && s.sensor != Sensor::Hi846) || s.packing != RawPacking::Csi2Raw10 ||
        s.bayerOrder != unsigned(rear) || s.width != (rear ? 2104u : 1632u) ||
        s.height != (rear ? 1560u : 1224u) || s.lineBytes != s.width / 4 * 5 ||
        s.stride != ((s.lineBytes + 15u) & ~size_t(15)) ||
        s.frameBytes != s.height * s.stride || d.width != s.width || d.height != s.height)
        return false;
    Span raw, y, uv;
    return span(Nv12Plane<const uint8_t>{s.data, s.stride, s.bytes}, s.stride, s.height, raw) &&
           nv12_detail::valid(d, y, uv) && !overlaps(raw, y) && !overlaps(raw, uv);
}

// IspPlan carries no sensor tag. Accept enabled plans only when their
// coefficients match this module's optimizeIsp interpolation at this CCT.
inline bool calibrated(const isp_detail::Profile &p, const IspPlan &a) {
    using isp_detail::blend;
    const int k = a.kelvin;
    if (a.black14 != p.black14 || k < p.gains[0].kelvin || k > p.gains[5].kelvin ||
        a.gainQ7[1] != 128 || a.rawBlsQ9 > 511) return false;
    unsigned i = 1;
    while (k > p.gains[i].kelvin) ++i;
    const auto &lo = p.gains[i - 1], &hi = p.gains[i];
    auto gain = [&](int x, int y) {
        return (blend(k, lo.kelvin, hi.kelvin, x, y) * 128 + 5000) / 10000;
    };
    if (a.gainQ7[0] != gain(lo.red, hi.red) || a.gainQ7[2] != gain(lo.blue, hi.blue))
        return false;
    unsigned j = 1;
    while (j + 1 < p.count && k > p.matrices[j].kelvin) ++j;
    const auto &l = p.matrices[j - 1], &r = p.matrices[j];
    for (unsigned n = 0; n < 9; ++n)
        if (a.ccmQ9[n] != blend(k, l.kelvin, r.kelvin, l.coeff[n], r.coeff[n]))
            return false;
    return true;
}

// Four MSBs bytes, then bits 1:0, 3:2, 5:4, 7:6 in pixel order.
// Remove the black pedestal before interpolating across the mosaic.
inline void unpack(const uint8_t *src, size_t width, int black, uint16_t *dst) {
    using Bytes = uint8_t __attribute__((vector_size(8)));
    using Words = uint16_t __attribute__((vector_size(16)));
    const auto pedestal = uint16_t(black);
    for (; width >= 8; width -= 8, src += 10, dst += 8) {
        // Two overlapping loads cover exactly ten bytes, even at the row end.
        Bytes a, b;
        __builtin_memcpy(&a, src, sizeof(a));
        __builtin_memcpy(&b, src + 2, sizeof(b));
        // b[3..7] holds the second group (shuffle indices 11..15).
        const Bytes high = __builtin_shufflevector(a, b, 0, 1, 2, 3, 11, 12, 13, 14);
        const Bytes low = __builtin_shufflevector(a, b, 4, 4, 4, 4, 15, 15, 15, 15);
        const Bytes bits = (low >> Bytes{0, 2, 4, 6, 0, 2, 4, 6}) & 3;
        const Words raw = (__builtin_convertvector(high, Words) << 2) |
                          __builtin_convertvector(bits, Words);
        const Words corrected = raw > pedestal ? raw - pedestal : 0;
        __builtin_memcpy(dst, &corrected, sizeof(corrected));
    }
    // A final four-pixel group is possible for standalone callers.
    if (width) {
        for (unsigned i = 0; i < 4; ++i) {
            const int v = (src[i] << 2) | ((src[4] >> (2 * i)) & 3);
            dst[i] = uint16_t(v > black ? v - black : 0);
        }
    }
}

// Four adjacent 2x2 Bayer cells per iteration. Both validated widths are
// multiples of eight. Keep sums in 16 bits (at most 4 * 1023), then convert
// exactly for the matrix and the unrounded full-range BT.601 chroma average.
using Samples = uint16_t __attribute__((vector_size(8)));
using Float4 = float __attribute__((vector_size(16)));
using Codes = uint8_t __attribute__((vector_size(4)));

struct Columns { Samples even, odd; };
inline Columns columns(const uint16_t *p) {
    uint16_t v __attribute__((vector_size(16)));
    __builtin_memcpy(&v, p, sizeof(v));
    return {__builtin_shufflevector(v, v, 0, 2, 4, 6),
            __builtin_shufflevector(v, v, 1, 3, 5, 7)};
}

inline Float4 asFloat(Samples v) {
    return __builtin_convertvector(v, Float4);
}

inline Codes reversed(Codes v) {
    return __builtin_shufflevector(v, v, 3, 2, 1, 0);
}

inline void store(uint8_t *p, Codes even, Codes odd) {
    const auto bytes = __builtin_shufflevector(even, odd, 0, 4, 1, 5, 2, 6, 3, 7);
    __builtin_memcpy(p, &bytes, sizeof(bytes));
}

// Host display choice: sRGB OETF, not a claim about an IFE gamma table.
// Interpolate in a shared immutable table, avoiding per-pixel powers.
struct Transfer {
    float code[4099];
    Transfer() {
        for (unsigned i = 0; i <= 4096; ++i) {
            const float x = i / 4096.f;
            code[i] = 255.f * (x <= 0.0031308f ? 12.92f * x :
                               1.055f * __builtin_powf(x, 1.f / 2.4f) - 0.055f);
        }
        // Keep the original last interpolation interval. Clipped white uses
        // its own constant pair so both endpoints are in bounds.
        code[4097] = code[4098] = 255.f;
    }
    Float4 operator()(Float4 x) const {
        const Float4 u = x <= 0.f ? 0.f : (x >= 1.f ? 4097.f : x * 4096.f);
        using Index = int32_t __attribute__((vector_size(16)));
        const Index i = __builtin_convertvector(u, Index);
        // Gather adjacent endpoints together. Each pair can start at an
        // odd float index, including the clipped-white pair at 4097.
        auto pair = [&](int32_t index) {
            float values __attribute__((vector_size(8)));
            __builtin_memcpy(&values, code + index, sizeof(values));
            return values;
        };
        const Float4 ab = __builtin_shufflevector(pair(i[0]), pair(i[1]), 0, 1, 2, 3);
        const Float4 cd = __builtin_shufflevector(pair(i[2]), pair(i[3]), 0, 1, 2, 3);
        const Float4 lo = __builtin_shufflevector(ab, cd, 0, 2, 4, 6);
        const Float4 hi = __builtin_shufflevector(ab, cd, 1, 3, 5, 7);
        return lo + (hi - lo) * (u - __builtin_convertvector(i, Float4));
    }
};

constexpr int black10(Sensor sensor) {
    return isp_detail::profiles[unsigned(sensor) - 1].black14 >> 4;
}

// With WB and CCM disabled, each bilinear sample is an exact multiple
// of 1/4 RAW code. Cache the same interpolated transfer at those points.
struct BlsTransfer {
    float code[4096];

    BlsTransfer(const Transfer &transfer, int black) {
        const float scale = 1.f / (1023 - black);
        for (unsigned i = 0; i < 4096; i += 4) {
            const Float4 x = float(i / 4) + Float4{0.f, .25f, .5f, .75f};
            const Float4 v = transfer(x * scale);
            __builtin_memcpy(code + i, &v, sizeof(v));
        }
    }
    template<int Black>
    static const BlsTransfer &get(const Transfer &transfer) {
        static const BlsTransfer table(transfer, Black);
        return table;
    }
    Float4 operator()(Float4 x) const {
        using Index = int32_t __attribute__((vector_size(16)));
        const Index i = __builtin_convertvector(x * 4.f, Index);
        return Float4{code[i[0]], code[i[1]], code[i[2]], code[i[3]]};
    }
};

inline Codes quantize(Float4 v) {
    const Float4 clipped = v <= 0.f ? 0.f : (v >= 255.f ? 255.f : v);
    return __builtin_convertvector(clipped + 0.5f, Codes);
}

// Dispatch once per frame, keeping the choice out of the pixel loop.
template<bool Correct, bool Shadows = false>
inline void render(Raw10View src, Nv12Buffer dst, const IspPlan *plan, bool rotate180,
                   const Transfer &transfer) {
    const int black = black10(src.sensor);
    const float scale = 1.f / (1023 - black);
    // Fuse gain and signed RGB matrix. Clamp only after the dot product.
    float matrix[9];
    if constexpr (Correct)
        for (unsigned i = 0; i < 9; ++i)
            matrix[i] = plan->ccmQ9[i] * plan->gainQ7[i % 3] * (scale / 65536.f);
    const float maxBls = Shadows ? plan->rawBlsQ9 / 512.f : 0.f;
    const bool red = src.sensor == Sensor::Ov13b10;
    const auto *bls = Correct ? nullptr : red
        ? &BlsTransfer::get<black10(Sensor::Ov13b10)>(transfer)
        : &BlsTransfer::get<black10(Sensor::Hi846)>(transfer);
    uint16_t rows[4][2104 + 2];
    size_t next = 0;
    for (size_t y = 0; y < src.height; y += 2) {
        while (next < src.height && next <= y + 2) {
            // One reflected sample at either end preserves Bayer phase.
            // All shifted loads stay within this row, including the last tile.
            uint16_t *line = rows[next % 4] + 1;
            unpack(src.data + next * src.stride, src.width, black, line);
            line[-1] = line[1];
            line[src.width] = line[src.width - 2];
            ++next;
        }
        const uint16_t *a = rows[(y ? y - 1 : 1) % 4] + 1, *b = rows[y % 4] + 1;
        const uint16_t *c = rows[(y + 1) % 4] + 1;
        const uint16_t *d = rows[(y + 2 < src.height ? y + 2 : y) % 4] + 1;
        const size_t dy = rotate180 ? src.height - y - 2 : y;
        uint8_t *low = dst.y.data + dy * dst.y.stride;
        uint8_t *y0 = rotate180 ? low + dst.y.stride : low;
        uint8_t *y1 = rotate180 ? low : low + dst.y.stride;
        uint8_t *uv = dst.uv.data + (dy / 2) * dst.uv.stride;
        for (size_t x = 0; x < src.width; x += 8) {
            Float4 cb{}, cr{};
            // H is the color at odd columns of the first row, V at even
            // columns of the second. The two sensors exchange red and blue.
            auto emit = [&](Float4 h, Float4 g, Float4 v) {
                const Float4 r = red ? h : v, bIn = red ? v : h;
                // Limit the fade to shadows. A bright reference in a mostly
                // dark scene still gets the calibrated transform at G10 >= 64.
                Float4 mix{};
                if constexpr (Shadows) {
                    const Float4 local = (64.f - g) * (1.f / 32);
                    mix = local <= 0.f ? 0.f : (local < maxBls ? local : maxBls);
                }
                auto channel = [&](unsigned i) {
                    const Float4 input = i == 0 ? r : i == 3 ? g : bIn;
                    if constexpr (!Correct) return (*bls)(input);
                    const Float4 output = matrix[i] * r + matrix[i + 1] * g + matrix[i + 2] * bIn;
                    if constexpr (Shadows) return transfer(output + mix * (input * scale - output));
                    return transfer(output);
                };
                const Float4 rCode = channel(0), gCode = channel(3), bCode = channel(6);
                const Float4 luma = 0.299f * rCode + 0.587f * gCode + 0.114f * bCode;
                cb += bCode - luma;
                cr += rCode - luma;
                return quantize(luma);
            };

            const Columns top = columns(a + x), first = columns(b + x);
            const Columns second = columns(c + x), bottom = columns(d + x);
            const Samples h0 = columns(b + x - 1).even + first.odd;
            const Samples h1 = columns(d + x - 1).even + bottom.odd;
            const Samples v0 = top.even + second.even;
            const Samples right = columns(c + x + 1).odd;
            const Samples v1 = columns(a + x + 1).odd + right;
            const Samples g01 = first.even + columns(b + x + 1).odd + top.odd + second.odd;
            const Samples g10 = first.even + bottom.even + columns(c + x - 1).even + second.odd;
            const Codes y00 = emit(asFloat(h0) * 0.5f, asFloat(first.even), asFloat(v0) * 0.5f);
            const Codes y01 = emit(asFloat(first.odd), asFloat(g01) * 0.25f, asFloat(v0 + v1) * 0.25f);
            const Codes y10 = emit(asFloat(h0 + h1) * 0.25f, asFloat(g10) * 0.25f, asFloat(second.even));
            const Codes y11 = emit(asFloat(first.odd + bottom.odd) * 0.5f, asFloat(second.odd),
                                   asFloat(second.even + right) * 0.5f);
            const Codes u = quantize(128.f + cb / (4.f * 1.772f));
            const Codes v = quantize(128.f + cr / (4.f * 1.402f));
            if (rotate180) {
                // Reverse all eight luma pixels but keep U before V in each pair.
                const size_t out = src.width - x - 8;
                store(y0 + out, reversed(y01), reversed(y00));
                store(y1 + out, reversed(y11), reversed(y10));
                store(uv + out, reversed(u), reversed(v));
            } else {
                store(y0 + x, y00, y01);
                store(y1 + x, y10, y11);
                store(uv + x, u, v);
            }
        }
    }
}

} // namespace raw_detail

// Optional 180-degree rotation during NV12 packing. Null/zero-kelvin plan means BLS only.
// Reject malformed frames/plans before writing. No heap or full-frame scratch.
[[nodiscard]] inline bool renderRaw10(Raw10View src, Nv12Buffer dst,
                                      const IspPlan *plan = nullptr, bool rotate180 = false) {
    using namespace raw_detail;
    if (!raw_detail::valid(src, dst)) return false;
    const auto &profile = isp_detail::profiles[unsigned(src.sensor) - 1];
    const bool enabled = plan && plan->kelvin;
    if (enabled && !calibrated(profile, *plan)) return false;
    static const Transfer transfer;
    if (enabled && plan->rawBlsQ9) render<true, true>(src, dst, plan, rotate180, transfer);
    else if (enabled) render<true>(src, dst, plan, rotate180, transfer);
    else render<false>(src, dst, plan, rotate180, transfer);
    return true;
}

} // namespace gkcam
#endif
