// SPDX-License-Identifier: BSD-2-Clause-Patent
// clang++ -std=c++17 -O2 tests/ecorr_host.cpp -o ecorr_host
#include "../board/gaokun3/native/GaokunPenMap.h"
#include "../board/gaokun3/native/GaokunPenFusion.h"
#include "../board/gaokun3/native/GaokunPenReport.h"
#include "../board/gaokun3/display/GaokunLandscape.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <initializer_list>

namespace {
using namespace gkpen;
using Status = TipCandidate::Status;

void rejectInvalid() {
    for (auto status : {Status::NoSignal, Status::InvalidAnchor, Status::Weak,
                        Status::Ambiguous, Status::Truncated, Status(255)})
        assert(!mapTipLandscape({status, 512, 512}, PenPitch::Csot).valid);
    for (auto panel : {PenPitch::Unknown, PenPitch(3), PenPitch(255)})
        assert(!mapTipLandscape({Status::Candidate, 512, 512}, panel).valid);
    for (auto panel : {PenPitch::Csot, PenPitch::Boe}) {
        assert(!mapTipLandscape({Status::Candidate, 40960, 0}, panel).valid);
        assert(!mapTipLandscape({Status::Candidate, 0, 61440}, panel).valid);
        assert(!mapTipLandscape({Status::Candidate, 65535, 65535}, panel).valid);
    }
}

// Independent reference: walk the physical cell boundaries in order,
// interpolating between adjacent entries like the EGoTouchRev solver.
void sweep(PenPitch panel) {
    TipCandidate tip{Status::Candidate, 20480, 0};
    double left = 0;
    int last = 65535;
    for (int i = 0; i < 60; ++i) {
        const bool inner = i >= 10 && i < 50;
        const double width = panel == PenPitch::Csot ?
            (inner ? 129./128 : 63./64) : (inner ? 63./64 : 33./32);
        const double right = left + width;
        for (int j = 0; j < 1024; ++j) {
            tip.colQ10 = uint16_t(i*1024 + j);
            const auto p = mapTipLandscape(tip, panel);
            const int corrected = int(left*(1024-j) + right*j);
            assert(p.valid && p.y == 32768 && p.x <= last);
            assert(p.x == std::lround(65535. * (61440-corrected) / 61440));
            last = p.x;
        }
        left = right;
    }
    assert(left == 60 && last == (panel == PenPitch::Csot ? 1 : 2));
    tip.colQ10 = 30720;
    last = 65536;
    for (tip.rowQ10 = 0; tip.rowQ10 < 40960; ++tip.rowQ10) {
        const auto p = mapTipLandscape(tip, panel);
        assert(p.valid && p.x == 32768 && p.y < last);
        assert(p.y == std::lround(65535. * (40960-tip.rowQ10) / 40960));
        last = p.y;
    }
    assert(last == 2);
}

void sensorToDesktop() {
    // Synthetic SPI20 frame, single center peak of 1024 at (row 7, col 42).
    uint8_t frame[PenWire::frameBytes] = {0, 0, 0, 0x5a, 0xa5, 0, 0, 7, 0, 42};
    frame[11 + 2*(4*9+4) + 1] = 4;
    constexpr uint16_t check = uint16_t(0u - 7 - 42 - 1024);
    frame[5] = uint8_t(check);
    frame[6] = uint8_t(check >> 8);
    const auto tip = estimateTip(PenWire::parse(frame, sizeof(frame)));
    assert(tip.valid() && tip.rowQ10 == 7680 && tip.colQ10 == 43520);
    const auto a = mapTipLandscape(tip, PenPitch::Csot);
    const auto b = mapTipLandscape(tip, PenPitch::Boe);
    assert(a.valid && a.x == 19008 && a.y == 53247);
    assert(b.valid && b.x == 19328 && b.y == 53247);
    frame[5] ^= 1;
    assert(!mapTipLandscape(estimateTip(PenWire::parse(frame, sizeof(frame))), PenPitch::Boe).valid);
}

// Synthetic capture times, proximity and contact confirmation. A valid
// transform alone cannot authorize publication or establish a fresh sample.
void handover() {
    static_assert(kPenAxisMax == 65535);
    PenFusion fusion;
    PenReport report;
    const auto position = [](TipCandidate tip, PenPitch panel, bool proximity) {
        const auto m = mapTipLandscape(tip, panel);
        return PenPosition{m.x, m.y, proximity, m.valid && proximity};
    };
    const auto expect = [&](PenEvents events, unsigned x, unsigned y, unsigned flags) {
        assert(events.count == 1);
        const auto p = events.points[0];
        assert(p.x == x && p.y == y && p.inRange == bool(flags & 2));
        assert(p.pressure == ((flags & 1) ? 65535 : 0));
        PenSample s{p.x, p.y, p.inRange, p.inRange, bool(flags & 1)};
        s.setNormalizedPressure16(p.pressure, p.inRange);
        assert(report.update(s));
        const auto *b = report.bytes;
        assert(b[1] == flags && b[2] == (x & 255) && b[3] == (x >> 8));
        assert(b[4] == (y & 255) && b[5] == (y >> 8));
    };
    const TipCandidate first{Status::Candidate, 0, 0};
    const TipCandidate last{Status::Candidate, 40959, 61439};
    const auto high = position(first, PenPitch::Csot, true);
    const auto low = position(last, PenPitch::Csot, true);
    const auto unknown = position(last, PenPitch::Unknown, true);
    constexpr FusionLimits limits{10, 10, 4095};
    assert(!fusion.restart(1, 100, limits).count);
    assert(!fusion.pressure({1, 100, 100}, 4095).count);
    expect(fusion.position({1, 101, 101}, high), 65535, 65535, 3);
    // Older invalid data cannot cancel. A same-time revocation must lift
    // at the last good point, even when mapping produced invalid zeroes.
    assert(!fusion.position({1, 100, 102}, unknown).count);
    expect(fusion.position({1, 101, 102}, unknown), 65535, 65535, 0);
    assert(!fusion.position({1, 102, 102}, low).count);
    expect(fusion.position({1, 103, 103}, low), 1, 2, 2);
    // A panel handover retires the former generation and its pressure.
    expect(fusion.restart(2, 110, limits), 1, 2, 0);
    const auto other = position(last, PenPitch::Boe, true);
    expect(fusion.position({2, 110, 110}, other), 2, 2, 2);
    assert(!fusion.position({1, 111, 111}, high).count);
    const auto absent = position(first, PenPitch::Boe, false);
    expect(fusion.position({2, 111, 111}, absent), 2, 2, 0);
    assert(!fusion.position({2, 112, 123}, other).count);
    expect(fusion.position({2, 123, 123}, other), 2, 2, 2);
    expect(fusion.poll(2, 134), 2, 2, 0);
    assert(!fusion.disconnect(2).count);
}

// Exercise the actual clockwise scanout on a miniature desktop. At sensor
// boundaries the largest pitch displacement (0.3125 cell) rounds back to
// the same node. Portrait HID coordinates are (+row, -col).
void scanout() {
    uint32_t desktop[41][61], portrait[61][41]{};
    for (unsigned y = 0; y <= 40; ++y)
        for (unsigned x = 0; x <= 60; ++x) desktop[y][x] = 1 + y*61 + x;
    assert(gaokunLandscape<uint32_t>(portrait, sizeof(portrait), sizeof(portrait[0]),
        desktop, sizeof(desktop), sizeof(desktop[0]), 61, 41, 1, [](uint32_t v) { return v; }));
    for (auto panel : {PenPitch::Csot, PenPitch::Boe}) {
        for (unsigned r = 0; r < 40; ++r) {
            for (unsigned c = 0; c < 60; ++c) {
                const auto p = mapTipLandscape({Status::Candidate, uint16_t(r*1024), uint16_t(c*1024)}, panel);
                assert(p.valid);
                const unsigned x = (p.x*60u + 32767u) / 65535u;
                const unsigned y = (p.y*40u + 32767u) / 65535u;
                assert(desktop[y][x] == portrait[60-c][r]);
            }
        }
    }
}
} // namespace

int main() {
    rejectInvalid();
    sweep(PenPitch::Csot);
    sweep(PenPitch::Boe);
    sensorToDesktop();
    handover();
    scanout();
    std::puts("PASS ecorr_host");
}
