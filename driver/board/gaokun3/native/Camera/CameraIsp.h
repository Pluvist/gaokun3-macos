// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef GKCAM_CAMERA_ISP_H
#define GKCAM_CAMERA_ISP_H

#include <stdint.h>
#include "CameraSensor.h"

namespace gkcam {

enum class IspDomain : uint8_t { Unknown, LinearAfterBlsBeforeWb, Nv12Full601 };

// Equal-weight RGB means over valid neutral cells in the 14-bit AWB grid.
// The caller excludes clipped cells and tags the source at capture time.
// Match frame sequence and stream generation before dispatching statistics.
struct IspStats {
    IspDomain domain;
    Sensor source;
    uint32_t neutralCells;
    uint16_t red, green, blue;
};

// Parameter units per linux-patches/patches/camera/0019, ife17x_params_*.
// Applied upstream of the IFE's full-range BT.601 output. No NV12 transform.
struct IspPlan {
    uint16_t kelvin; // zero disables the entire plan
    uint16_t black14;
    uint16_t gainQ7[3]; // RGB
    int16_t ccmQ9[9];   // RGB row major, shift = 2, all offsets zero
    // Software RAW only: maximum fraction of uncorrected linear RGB (0..511).
    // Keep the calibrated gains and CCM intact for validation and replay.
    uint16_t rawBlsQ9 = 0;
};

namespace isp_detail {

struct Gain {
    uint16_t kelvin, red, blue; // reference gains scaled by 10000
    constexpr int32_t difference() const { return int32_t(red) - blue; }
};
struct Matrix {
    uint16_t kelvin;
    int16_t coeff[9];
};
struct Profile {
    uint16_t black14;
    const Gain (&gains)[6];
    const Matrix *matrices;
    unsigned count;
};

#include "CameraIspData.inc"

// Interpolate within a bracketing interval, rounding signed values symmetrically.
// Gains/kelvin span at most 65535 over 10000 K. The inverse curve interpolates
// at most 10000 K over a gain difference span <= 131070. Both fit int32_t.
inline int32_t blend(int32_t x, int32_t lo, int32_t hi, int32_t a, int32_t b)
{
    if (x <= lo || hi <= lo) return a;
    if (x >= hi) return b;
    const int32_t span = hi - lo;
    const int32_t sum = a * (hi - x) + b * (x - lo);
    return (sum + (sum < 0 ? -span / 2 : span / 2)) / span;
}

// Grid classification needs only these three values. Keep the nine CCM
// interpolations out of the per-cell path, including for rejected cells.
struct WhiteBalance {
    uint16_t kelvin, redQ7, blueQ7;
};

// Estimate the illuminant from neutral cells only. This small bounded fit to
// the CC0 qcom-ife colourGains curves does not implement libipa's Bayes model.
[[nodiscard]] inline WhiteBalance fitWhiteBalance(Sensor sensor, const IspStats *stats)
{
    const unsigned id = static_cast<uint8_t>(sensor);
    if (!id || id > sizeof(profiles) / sizeof(profiles[0]) || !stats ||
        stats->domain != IspDomain::LinearAfterBlsBeforeWb || stats->source != sensor ||
        !stats->neutralCells || stats->neutralCells > 160u * 90u || // IFE17x AWB_BG maximum
        !stats->red || !stats->green || !stats->blue ||
        stats->red >= 16383 || stats->green >= 16383 || stats->blue >= 16383)
        return {};

    // For a neutral patch the required gains are G/R and G/B. Their difference
    // is strictly increasing at all six reference temperatures for each module.
    const Profile &p = profiles[id - 1];
    const int32_t green = int32_t(stats->green) * 10000;
    const int32_t d = (green + stats->red / 2) / stats->red -
                      (green + stats->blue / 2) / stats->blue;
    unsigned i = 1;
    for (; i < 5 && d > p.gains[i].difference(); ++i) {}
    const Gain &a = p.gains[i - 1], &b = p.gains[i];
    const int32_t k = blend(d, a.difference(), b.difference(), a.kelvin, b.kelvin);
    const int32_t r = blend(k, a.kelvin, b.kelvin, a.red, b.red);
    const int32_t t = blend(k, a.kelvin, b.kelvin, a.blue, b.blue);

    return {static_cast<uint16_t>(k), static_cast<uint16_t>((r * 128 + 5000) / 10000),
            static_cast<uint16_t>((t * 128 + 5000) / 10000)};
}

[[nodiscard]] inline IspPlan makePlan(Sensor sensor, WhiteBalance wb)
{
    const unsigned id = static_cast<uint8_t>(sensor);
    if (!wb.kelvin || !id || id > sizeof(profiles) / sizeof(profiles[0])) return {};
    const Profile &p = profiles[id - 1];
    const int32_t k = wb.kelvin;
    IspPlan out{};
    out.kelvin = wb.kelvin;
    out.black14 = p.black14;
    out.gainQ7[0] = wb.redQ7;
    out.gainQ7[1] = 128;
    out.gainQ7[2] = wb.blueQ7;

    // CCM breakpoints differ from the AWB knots. Use the closest endpoint
    // beyond their range and preserve constant plateaus between regions.
    unsigned j = 1;
    for (; j + 1 < p.count && k > p.matrices[j].kelvin; ++j) {}
    const Matrix &left = p.matrices[j - 1], &right = p.matrices[j];
    for (unsigned n = 0; n < 9; ++n)
        out.ccmQ9[n] = static_cast<int16_t>(blend(k, left.kelvin, right.kelvin,
                                                  left.coeff[n], right.coeff[n]));
    return out;
}

} // namespace isp_detail

[[nodiscard]] inline IspPlan optimizeIsp(Sensor sensor, const IspStats *stats)
{
    return isp_detail::makePlan(sensor, isp_detail::fitWhiteBalance(sensor, stats));
}

} // namespace gkcam
#endif
