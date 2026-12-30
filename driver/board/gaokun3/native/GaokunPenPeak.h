// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "GaokunPenWire.h"

namespace gkpen {

// HPP3 TX1 sensor coordinates, before panel pitch correction or rotation.
// EGoTouchRev AsaTypes/Hpp3Runtime/CoordinateSolver use 1024 units per cell,
// with cell i centered at i*1024 + 512. In the native portrait panel axes
// +row is +X and +column is -Y (VhfReporterStylusPacketHelper and gk3pend).
// A candidate says nothing about proximity, contact or IF0 pressure.
struct TipCandidate {
    static constexpr int rows = 40, cols = 60, unit = 1024;
    enum class Status : uint8_t { NoSignal, InvalidAnchor, Weak, Ambiguous, Truncated, Candidate };
    Status status = Status::NoSignal;
    uint16_t rowQ10 = 0; // [0, 40960)
    uint16_t colQ10 = 0; // [0, 61440)

    bool valid() const noexcept { return status == Status::Candidate; }
};

// One qualified, current PenWire frame. Its backing bytes must stay stable.
// The caller owns freshness and master noise/finger checks. TX2 tilt and
// panel-specific gain, pitch and edge compensation need separate calibration.
// At a physical edge the moment uses only real cells and can be biased inward.
[[nodiscard]] inline TipCandidate estimateTip(const PenWire &frame) noexcept {
    using Status = TipCandidate::Status;
    constexpr int side = PenWire::gridSide, mid = side / 2;
    static_assert(side == 9);
    const auto &grid = frame.tx1;
    if (frame.status != PenWire::Status::Signal || !grid.available()) return {};
    const int ar = grid.anchorRow(), ac = grid.anchorCol();
    // Reject unknown high bits as well as partial sentinels. Never wrap a
    // bad anchor into a plausible edge position.
    if (ar >= TipCandidate::rows || ac >= TipCandidate::cols)
        return {Status::InvalidAnchor};

    // Local (4,4) is the anchor. Slots past the sensor can carry crosstalk.
    const int top = ar < mid ? mid - ar : 0;
    const int left = ac < mid ? mid - ac : 0;
    const int bottom = ar + mid < TipCandidate::rows ? side : mid + TipCandidate::rows - ar;
    const int right = ac + mid < TipCandidate::cols ? side : mid + TipCandidate::cols - ac;
    const auto read = [&](int r, int c) {
        int16_t sample = 0;
        grid.sample(static_cast<size_t>(r), static_cast<size_t>(c), sample);
        return int(sample);
    };

    // EGoTouchRev GridFeatureExtractor seeds above 199 and drops regions
    // of 10+ strong cells. gk3pend also requires 200 at the anchor. Account
    // for the positive row pedestal observed on CSOT before testing shape.
    constexpr int seed = 200;
    if (read(mid, mid) < seed) return {Status::Weak};
    int16_t floor[side];
    int peak = 0;
    for (int r = top; r < bottom; ++r) {
        int low = INT16_MAX, high = 0;
        for (int c = left; c < right; ++c) {
            const int v = read(r, c);
            if (v < low) low = v;
            if (v > high) high = v;
        }
        floor[r] = int16_t(low > 0 ? low : 0);
        if (high - floor[r] > peak) peak = high - floor[r];
    }
    const auto signal = [&](int r, int c) { return read(r, c) - floor[r]; };
    if (signal(mid, mid) < seed) return {Status::Weak};

    // Every seed or cell above half-height must have a strictly uphill
    // path through axial neighbours to one summit. A half-cell split can
    // tie two adjacent electrodes on either axis. Require the entire tied
    // rectangle, excluding diagonal pairs, wider plateaus and separate
    // lobes even if one is weaker.
    int r0 = side, r1 = -1, c0 = side, c1 = -1, tied = 0, strong = 0;
    for (int r = top; r < bottom; ++r) {
        for (int c = left; c < right; ++c) {
            const int v = signal(r, c);
            if (v > peak / 2) {
                if (++strong >= 10) return {Status::Ambiguous};
            } else if (v < seed) continue;
            if (v < peak) {
                if ((r > top && signal(r-1, c) > v) || (r+1 < bottom && signal(r+1, c) > v) ||
                    (c > left && signal(r, c-1) > v) || (c+1 < right && signal(r, c+1) > v))
                    continue;
                return {Status::Ambiguous};
            }
            if (r < r0) r0 = r;
            if (r > r1) r1 = r;
            if (c < c0) c0 = c;
            if (c > c1) c1 = c;
            ++tied;
        }
    }
    if (r1-r0 > 1 || c1-c0 > 1 || tied != (r1-r0+1)*(c1-c0+1))
        return {Status::Ambiguous};
    if ((r0 == 0 && ar > mid) || (r1 == side-1 && ar+mid+1 < TipCandidate::rows) ||
        (c0 == 0 && ac > mid) || (c1 == side-1 && ac+mid+1 < TipCandidate::cols))
        return {Status::Truncated};

    // Keep two rings to capture the shoulders of a split peak. Normalize
    // once per axis so a common gain cancels above the qualification floor.
    // At most 6*6 positive int16 samples, local indices 0..8. Widen only
    // for Q10 scaling. The summit guarantees a nonzero denominator.
    int mass = 0, row = 0, col = 0;
    for (int r = top; r < bottom; ++r) {
        if (r < r0-2 || r > r1+2) continue;
        for (int c = left; c < right; ++c) {
            if (c < c0-2 || c > c1+2) continue;
            const int w = signal(r, c);
            if (w <= 0) continue;
            // A disconnected strip below both gates can outweigh the
            // summit in aggregate. Only keep weak shoulders that rise
            // toward it. With two rings this step lands on the summit
            // or immediately beside it, including at physical edges.
            if (w < seed && w <= peak / 2) {
                const int innerRow = r + (r < r0) - (r > r1);
                const int innerCol = c + (c < c0) - (c > c1);
                if (signal(innerRow, innerCol) <= w) continue;
            }
            mass += w;
            row += w * r;
            col += w * c;
        }
    }
    const auto coordinate = [&](int anchor, int moment) {
        constexpr int unit = TipCandidate::unit;
        const int local = int((int64_t(moment) * unit + mass/2) / mass);
        return uint16_t((anchor - mid) * unit + unit/2 + local);
    };
    return {Status::Candidate, coordinate(ar, row), coordinate(ac, col)};
}

} // namespace gkpen
