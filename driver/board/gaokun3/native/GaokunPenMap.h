// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>
#include "GaokunPenPeak.h"

namespace gkpen {

// Select only for a positively identified panel. The two corrections have
// opposite signs. Bind the pitch and display orientation to the capture
// generation. Discard queued samples on a panel or orientation change.
enum class PenPitch : uint8_t { Unknown, Csot, Boe };

struct MappedTip {
    uint16_t x = 0, y = 0; // absolute desktop axes, 0..65535
    bool valid = false;    // geometry only, no freshness, proximity or contact decision
};

// Input is the uncorrected TX1 centroid. It already includes the half-cell
// offset. Local triangle-solver tuning and tilt correction do not apply here.
// Output is for full-screen DPU Orientation::ClockwiseMac / gaokunLandscape.
// Do not pass it through the touch adapter's rotation a second time.
[[nodiscard]] inline MappedTip mapTipLandscape(const TipCandidate &tip, PenPitch panel) noexcept {
    static_assert(TipCandidate::rows == 40 && TipCandidate::cols == 60 && TipCandidate::unit == 1024);
    constexpr uint32_t rowSpan = TipCandidate::rows * TipCandidate::unit;
    constexpr uint32_t colSpan = TipCandidate::cols * TipCandidate::unit;
    if (!tip.valid() || tip.rowQ10 >= rowSpan || tip.colQ10 >= colSpan ||
        (panel != PenPitch::Csot && panel != PenPitch::Boe)) return {};

    // EGoTouchRev 6365e32 Dim1PitchMap (W273AS2700, W273AS1300/1310).
    // In 1/128 cells the outer ten columns on each side and the middle
    // forty have constant, distinct widths. Integrate the distance in each
    // zone then truncate once to Q10 as in Asa::SensorPitchSizeMap.
    constexpr uint32_t end = 10 * TipCandidate::unit;
    const uint32_t col = tip.colQ10;
    const uint32_t outer = (col < end ? col : end) +
                           (col > colSpan - end ? col - (colSpan - end) : 0u);
    const uint32_t outerPitch = panel == PenPitch::Csot ? 126u : 132u;
    const uint32_t innerPitch = panel == PenPitch::Csot ? 129u : 126u;
    const uint32_t physicalCol = (outer * outerPitch + (col - outer) * innerPitch) / 128u;

    // VhfReporterStylusPacketHelper: portrait (row, 1-col). Inverse of
    // clockwise scanout (1-y, x) gives desktop (1-col, 1-row), matching
    // TsaCoreSolver::MakeStylusReport and HimaxFrame.c. Keep subpixel
    // precision by skipping the intermediate portrait HID and pixel grids.
    // The Q10 spans are exclusive. Preserve their physical scale instead of
    // stretching the last cell center to the bezel.
    const auto reverseAxis = [](uint32_t pos, uint32_t span) {
        // Maximum numerator is 61440*65535 + 30720, within uint32_t.
        return uint16_t(((span - pos) * 65535u + span / 2u) / span);
    };
    return {reverseAxis(physicalCol, colSpan), reverseAxis(tip.rowQ10, rowSpan), true};
}

} // namespace gkpen
