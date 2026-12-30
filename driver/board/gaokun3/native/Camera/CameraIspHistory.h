// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef GKCAM_CAMERA_ISP_HISTORY_H
#define GKCAM_CAMERA_ISP_HISTORY_H

#include "CameraSensor.h"
#include "CameraIsp.h"

namespace gkcam {

// Decoded 14-bit means. The producer must check grid bounds and channel
// counts, merge the two greens, and mark clipped or incomplete cells invalid.
struct IspCell {
    uint16_t red, green, blue;
    bool valid;
};

struct IspFrame {
    Sensor sensor;
    uint64_t generation, sequence;
};

struct IspObservation {
    uint64_t generation, sequence; // captured with stats, never relabel on arrival
    IspStats stats;
};

namespace history_detail {

inline constexpr uint32_t minCells = 8;
inline constexpr uint32_t minGreen = 512; // post-BLS, 14-bit

inline uint32_t distance(uint32_t a, uint32_t b) { return a > b ? a - b : b - a; }

// Small differences between G/R and G/B alone don't establish neutrality.
// Both corrected channels must agree with green to within 8/128.
inline isp_detail::WhiteBalance candidate(Sensor sensor, const IspStats &s)
{
    if (s.green < minGreen) return {};
    const auto p = isp_detail::fitWhiteBalance(sensor, &s);
    if (!p.kelvin || distance(s.red * p.redQ7, s.green * 128u) > s.green * 8u ||
        distance(s.blue * p.blueQ7, s.green * 128u) > s.green * 8u) return {};
    return p;
}

inline uint32_t smooth(uint32_t old, uint32_t current)
{
    // Snap the final two codes to avoid an integer rounding fixed point.
    return distance(old, current) <= 2 ? current : (3 * old + current + 2) / 4;
}

// A bounded histogram allows the IFE path to reduce cells as they arrive.
// Counts fit in uint32_t (at most 14400 * 16382 per colour).
class Neutrals {
    struct Bin { uint32_t n, r, g, b; };
    Bin bins[11]{};
    uint32_t eligible = 0;
    Sensor source;

public:
    explicit Neutrals(Sensor sensor) : source(sensor) {}
    void add(const IspCell &c) {
        if (!c.valid) return;
        const IspStats s{IspDomain::LinearAfterBlsBeforeWb, source, 1, c.red, c.green, c.blue};
        const auto p = candidate(source, s);
        if (p.kelvin < 2300 || p.kelvin > 7500) return;
        Bin &bin = bins[(p.kelvin - 2300) / 500];
        ++eligible;
        ++bin.n;
        bin.r += c.red;
        bin.g += c.green;
        bin.b += c.blue;
    }

    IspStats finish() const {
        Bin best{};
        for (unsigned i = 0; i + 2 < 11; ++i) {
            const Bin &a = bins[i], &b = bins[i + 1], &c = bins[i + 2];
            const uint32_t n = a.n + b.n + c.n;
            if (n > best.n)
                best = {n, a.r + b.r + c.r, a.g + b.g + c.g, a.b + b.b + c.b};
        }
        if (best.n < minCells || best.n * 3 < eligible * 2) return {};
        const auto mean = [best](uint32_t sum) { return uint16_t((sum + best.n / 2) / best.n); };
        return {IspDomain::LinearAfterBlsBeforeWb, source, best.n,
                mean(best.r), mean(best.g), mean(best.b)};
    }
};

} // namespace history_detail

[[nodiscard]] inline IspStats selectIspNeutrals(Sensor source, IspDomain domain,
                                               const IspCell *cells, uint32_t count)
{
    if (!cells || count < history_detail::minCells || count > 160u * 90u ||
        domain != IspDomain::LinearAfterBlsBeforeWb || !identityFor(source)) return {};
    history_detail::Neutrals selected(source);
    for (uint32_t i = 0; i < count; ++i) selected.add(cells[i]);
    return selected.finish();
}

// One serialized instance per stream. Call once per expected capture, using
// the scheduler's identity independently of the result. Generations increase
// on reopen. Reset explicitly before counter rollover or stream destruction.
class IspHistory {
public:
    void reset() { *this = IspHistory{}; }

    // kelvin == 0: skip application. Never replay a plan for missing data.
    [[nodiscard]] IspPlan update(IspFrame expected, const IspObservation *obs)
    {
        using namespace history_detail;
        const bool same = expected.sensor == last_.sensor && expected.generation == last_.generation;
        // Keep the high-water mark when rejecting a replay.
        if (!identityFor(expected.sensor) || expected.generation < last_.generation ||
            (same && expected.sequence <= last_.sequence)) return reject();
        if (!same || expected.sequence - last_.sequence != 1) red_ = blue_ = 0;
        last_ = expected;
        if (!obs || obs->generation != expected.generation || obs->sequence != expected.sequence ||
            obs->stats.neutralCells < minCells) return reject();
        const IspStats &s = obs->stats;
        const auto raw = candidate(expected.sensor, s);
        if (!raw.kelvin) return reject();

        // Filter chromaticity, never exposure, gains or matrix coefficients.
        // At G=12288 even the lowest allowed red gain (120 Q7) with the
        // residual allowance needs at most 12288 * 136 / 120 < 16383.
        constexpr uint32_t green = 12288;
        const uint32_t r = (s.red * green + s.green / 2) / s.green;
        const uint32_t b = (s.blue * green + s.green / 2) / s.green;
        if (16 * distance(red_, r) > red_ || 16 * distance(blue_, b) > blue_) {
            red_ = r;
            blue_ = b;
            return isp_detail::makePlan(expected.sensor, raw); // first frame or illuminant step
        }
        red_ = smooth(red_, r);
        blue_ = smooth(blue_, b);
        if (red_ == r && blue_ == b) return isp_detail::makePlan(expected.sensor, raw);
        const IspStats filtered{s.domain, s.source, s.neutralCells, uint16_t(red_), green,
                                uint16_t(blue_)};
        return optimizeIsp(expected.sensor, &filtered);
    }

private:
    IspPlan reject()
    {
        red_ = blue_ = 0;
        return {};
    }

    IspFrame last_{};
    uint32_t red_ = 0, blue_ = 0;
};

} // namespace gkcam
#endif
