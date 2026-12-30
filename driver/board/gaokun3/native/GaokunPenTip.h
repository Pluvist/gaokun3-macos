// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "GaokunPenWire.h"

namespace gkpen {

// Evidence for EGoTouchRev 6365e32 HPP3 default PressureSolver + post.
// TX1/TX2 are the selected peak sums, never the anchor amplitudes. Edge
// tests use pitch-corrected sensor cells, before tilt or display rotation.
struct Hpp3Signals {
    uint16_t tx1 = 0, tx2 = 0, colNet = 0, rowNet = 0;
    bool colEdge = false, rowEdge = false, available = false;
};

// A sufficient subset of GridFeatureExtractor, for the interior of either
// supported panel only. A 9x9 window reaches 4 cells each way. Leave one
// full cell at both row ends and two at the pitch-corrected column ends
// (126/128 < 1). No possible local coordinate can require an edge signal.
// Caller must separately validate position, proximity and master evidence.
[[nodiscard]] inline Hpp3Signals interiorSignals(const PenWire &w) noexcept {
    const auto &g = w.tx1;
    if (w.status != PenWire::Status::Signal || !g.available() ||
        g.anchorRow() < 5 || g.anchorRow() >= 40 - 5 ||
        g.anchorCol() < 6 || g.anchorCol() >= 60 - 6) return {};
    static_assert(PenWire::gridSide == 9);
    const auto read = [&](int r, int c) {
        int16_t v = 0;
        g.sample(r, c, v);
        return int(v);
    };
    const int peak = read(4, 4);
    if (peak < 200) return {};
    int sum = 0, strong = 0;
    for (int r = 0; r < 9; ++r) {
        for (int c = 0; c < 9; ++c) {
            const int v = read(r, c);
            // Every other raw seed has a strictly greater 8-neighbour.
            // No other region can start, and the unique summit cannot
            // grow to 10 cells. Thus no region cleanup changes its sum.
            if (v >= 200 && (r != 4 || c != 4) &&
                read(r + (r < 4) - (r > 4), c + (c < 4) - (c > 4)) <= v)
                return {};
            if (v > peak / 2 && ++strong == 10) return {};
            if (r >= 3 && r <= 5 && c >= 3 && c <= 5) sum += v;
        }
    }
    // Signed raw sum. No pedestal subtraction or per-cell rectification.
    return {uint16_t(sum < 0 ? 0 : sum > 65535 ? 65535 : sum), 0, 0, 0,
            false, false, true};
}

enum class Hpp3Mode : uint8_t { Unknown, Raw12, Raw14 };
enum class Hpp3Order : uint8_t { Direct, InCell };
struct Hpp3Force {
    uint16_t newest = 0; // IF0 LE16 at offset 9, before scaling
    uint8_t freq1 = 0, freq2 = 0;
    Hpp3Mode mode = Hpp3Mode::Unknown; // independently established

    // Optional InCell amplitude, never a replacement for the hover gate.
    uint16_t historical = 0;

    static constexpr uint16_t maximum(Hpp3Mode mode) noexcept {
        return mode == Hpp3Mode::Raw12 ? 4095 : mode == Hpp3Mode::Raw14 ? 16382 : 0;
    }
    // PenPressurePacketParser scales before PressureSolver tests slot 3
    // for hover. Raw14 values 1..3 are therefore releases too.
    static constexpr uint16_t scale(uint16_t raw, Hpp3Mode mode) noexcept {
        return mode == Hpp3Mode::Raw14 ? raw / 4 : raw;
    }
};

// Positive output is a software contact candidate, never an independent
// tip switch. Run once per accepted HPP3 coordinate, not per USB report.
// One instance per capture generation. Reset on any discontinuity, timeout,
// loss of proximity, cancellation or reconfiguration. No cached IF0 input.
class Hpp3Tip {
    uint16_t previous = 0;
    uint8_t freq1 = 0, freq2 = 0, debounce = 0;
    Hpp3Mode active = Hpp3Mode::Unknown;
    bool weak = false, edgeWeak = false;

public:
    void reset() noexcept { *this = {}; }

    // Factory curve. Horner coefficients round(c[i] * 4096^i * 2^32);
    // normalized x/4096 keeps all signed intermediates below 2^61.
    // See host test for bit-for-bit truncation over all 4096 inputs.
    static constexpr uint16_t curve(uint16_t x) noexcept {
        if (x > 4095) return 0;
        if (x == 4095) return 4095;
        if (x <= 11) return x ? 1 : 0;
        if (x <= 127) return uint16_t(x * x / 127);
        int64_t q = -19364815563751LL;
        q = q * x / 4096 + 77440295430807LL;
        q = q * x / 4096 - 116132083672766LL;
        q = q * x / 4096 + 77402487409032LL;
        q = q * x / 4096 - 1758006502235LL;
        return uint16_t(q >> 32);
    }

    // pairVerified includes current in-range XY, matching capture epoch,
    // freshness, packet validity and ordering. The caller owns those checks.
    [[nodiscard]] uint16_t step(const Hpp3Signals &s, Hpp3Force f,
                                bool pairVerified) noexcept {
        const uint16_t maximum = Hpp3Force::maximum(f.mode);
        if (!pairVerified || !s.available || !maximum || f.newest > maximum) {
            reset();
            return 0;
        }
        if (active != f.mode) reset();
        if (active != Hpp3Mode::Unknown && (f.freq1 != freq1 || f.freq2 != freq2))
            debounce = 2;
        active = f.mode;
        freq1 = f.freq1;
        freq2 = f.freq2;
        if (debounce) {
            --debounce;
            edgeWeak = false;
        }

        // Hover always wins. Apply the Q7 filter to the selected amplitude.
        const uint16_t newest = Hpp3Force::scale(f.newest, f.mode);
        const uint16_t earlier = Hpp3Force::scale(f.historical, f.mode);
        uint16_t p = curve(newest && earlier && f.historical <= maximum ? earlier : newest);
        if (!p) weak = false;
        if (weak) weak = s.tx1 <= 3200;
        else weak = !s.colEdge && !s.rowEdge && s.tx1 < 2200;
        if (weak) p = 0;
        if (p && previous) p = uint16_t((previous + p) / 2);
        previous = p; // pre-edge history, including suppressed edge frames
        if (!p) {
            edgeWeak = false;
            return 0;
        }

        const unsigned col = s.colNet ? s.colNet : s.tx1;
        const unsigned row = s.rowNet ? s.rowNet : s.tx2;
        if (edgeWeak) {
            edgeWeak = (s.colEdge && col <= 3000) || (s.rowEdge && row <= 3000);
        } else {
            const unsigned low = s.colEdge && s.rowEdge ? 1000 : 1500;
            edgeWeak = (s.colEdge && col < low) || (s.rowEdge && row < low);
        }
        return edgeWeak ? 0 : p;
    }
};

} // namespace gkpen
