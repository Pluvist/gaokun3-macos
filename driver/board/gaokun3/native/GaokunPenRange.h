// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "GaokunPenWire.h"

namespace gkpen {

// Same sensor coordinates, no display transforms. Sample the preprocessed
// master cell at the current slave anchor against the live macro_threshold.
// Caller owns serialization, frame integrity, de-duplication and generation.
struct MasterEvidence {
    uint64_t us;     // same monotonic clock as the slave capture
    uint32_t seq;    // nonzero, increments once per master, skips zero
    uint16_t noise;  // master status word 24
    bool touched;    // radius 0
};

// Negative evidence and admission delay from linux-patches 023f5d7 input
// 0029. Passing is only permission to solve/check a new XY, never a tip
// switch, an event or proof of pairing. Reset at every break in ownership.
class PenRange {
    struct Anchor {
        uint64_t us;
        int row, col;
        bool near(const Anchor &b) const noexcept {
            return row - b.row <= 4 && b.row - row <= 4 &&
                   col - b.col <= 4 && b.col - col <= 4;
        }
    };
    Anchor pass{}, entry{};
    uint64_t lastUs = 0, missingSince = 0, masterUs = 0;
    uint32_t masterSeq = 0;
    unsigned count = 0;
    bool passed = false, missed = false;

public:
    enum class Result : uint8_t { NoSignal, Unverified, Noise, Touch, Wait, Candidate };
    void reset() noexcept { *this = {}; }

    // One new frame at a time. No pass without a fresh master. Entry needs
    // two subsequent master frames actually observed, with no skipped
    // sequence. Neither stale evidence nor a 50 ms wait waives this.
    [[nodiscard]] Result observe(uint64_t us, const PenWire &frame,
                                 const MasterEvidence &m) noexcept {
        const auto &g = frame.tx1;
        int16_t center = 0;
        if (us < lastUs ||
            (frame.status != PenWire::Status::NoPen &&
             (frame.status != PenWire::Status::Signal || !g.sample(4, 4, center) ||
              g.anchorRow() >= 40 || g.anchorCol() >= 60))) {
            reset();
            return Result::Unverified;
        }
        auto miss = [&](Result why) {
            if (!missed) missingSince = us;
            missed = true;
            lastUs = us;
            return why;
        };
        if (frame.status == PenWire::Status::NoPen || center < 200)
            return miss(Result::NoSignal);

        if (!m.seq || m.us > us || us - m.us >= 50000 || m.us < masterUs ||
            (masterSeq && ((masterSeq == m.seq) != (masterUs == m.us)))) {
            reset();
            return Result::Unverified;
        }
        const bool advance = masterSeq != m.seq;
        const uint32_t next = masterSeq == UINT32_MAX ? 1 : masterSeq + 1;
        // A fresh timestamp does not make a counter restart continuous.
        // Requalify this anchor after reprobe, even while the old pass
        // would still be recent. Preserve only the exact skip-zero wrap.
        if (m.seq < masterSeq && m.seq != next) reset();
        if (advance && m.seq != next) count = 0;
        masterUs = m.us;
        masterSeq = m.seq;
        if (m.noise >= 3000 || m.touched) {
            count = 0;
            return miss(m.noise >= 3000 ? Result::Noise : Result::Touch);
        }

        const Anchor a{us, g.anchorRow(), g.anchorCol()};
        // Match ktime_ms_delta truncation in patch 0029.
        const bool recent = passed && a.near(pass) && (us - pass.us) / 1000 <= 150 &&
            (!missed || (lastUs - missingSince < 30000 && us - lastUs < 30000));
        if (!recent) {
            if (!count || !a.near(entry) || (us - entry.us) / 1000 > 30) count = 1;
            else if (advance) ++count;
            entry = a;
            if (count < 3) return miss(Result::Wait);
        }
        count = 0;
        passed = true;
        missed = false;
        lastUs = us;
        pass = a;
        return Result::Candidate;
    }
};

} // namespace gkpen
