// SPDX-License-Identifier: BSD-2-Clause-Patent
// clang++ -std=c++17 -O2 tests/epalm_host.cpp -o epalm_host
#include "../board/gaokun3/native/GaokunPenPalm.h"
#include "../board/gaokun3/native/GaokunPenFusion.h"
#include <cassert>
#include <cstdio>

namespace {
using namespace gkpen;
// Synthetic calibration only.
constexpr PalmCalibration cal{500, 1000, 4000, 5, 10, true, 1};
constexpr PalmPen pen{1000, 2000, 95, 90, true, true, true, true, 1};
constexpr PalmContact palm{1, 1300, 2800, 4000, true}; // 3/5, 4/5 on ellipse

bool hides(PalmContact t = palm, PalmPen p = pen, PalmCalibration c = cal, uint64_t now = 100) {
    return PenPalm{}.frame(&t, 1, false, now, &p, c) == 1;
}

void verification() {
    assert(hides());
    assert(!hides({}, pen));
    assert(!hides(palm, {}));
    assert(!hides(palm, pen, {}));
    auto c = cal;
    c.verified = false;
    assert(!hides(palm, pen, c));
    c = cal;
    c.positionAgeUs = 0;
    auto current = pen;
    current.tipUs = current.positionUs;
    assert(!hides(palm, current, c, current.positionUs));
    c = cal;
    c.tipAgeUs = 0;
    assert(!hides(palm, current, c, current.positionUs));
    c = cal;
    c.generation = current.generation = 0;
    assert(!hides(palm, current, c, current.positionUs));
    const int32_t bad[] = {INT32_MIN, -1, 0, 65536, INT32_MAX};
    for (int32_t v : bad) {
        c = cal;
        c.radiusX = v;
        assert(!hides(palm, pen, c));
        c = cal;
        c.radiusY = v;
        assert(!hides(palm, pen, c));
        c = cal;
        c.minMajor = v;
        assert(!hides(palm, pen, c));
        if (!v) continue;
        const int32_t edge = v < 0 ? 0 : 65535;
        auto p = pen;
        auto t = palm;
        p.x = v;
        t.x = edge;
        assert(!hides(t, p));
        p.x = edge;
        t.x = v;
        assert(!hides(t, p));
        p = pen;
        t = palm;
        p.y = v;
        t.y = edge;
        assert(!hides(t, p));
        p.y = edge;
        t.y = v;
        assert(!hides(t, p));
        t = palm;
        t.major = v;
        assert(!hides(t));
    }
    for (unsigned flags = 0; flags < 16; ++flags) {
        auto p = pen;
        p.positionVerified = flags & 1;
        p.inRange = flags & 2;
        p.tipVerified = flags & 4;
        p.tipDown = flags & 8;
        assert(hides(palm, p) == (flags == 15));
    }
    auto t = palm;
    t.verified = false;
    assert(!hides(t));
}

void timing() {
    const uint64_t samples[] = {0, 89, 90, 94, 95, 96, 99, 100, 101, UINT64_MAX};
    for (uint64_t xy : samples) for (uint64_t tip : samples) {
        auto p = pen;
        p.positionUs = xy;
        p.tipUs = tip;
        assert(hides(palm, p) == (90 <= tip && tip <= xy && 95 <= xy && xy <= 100));
    }
    auto p = pen;
    p.tipUs = UINT64_MAX - 7;
    p.positionUs = 0;
    assert(hides(palm, p, cal, 2));
    assert(!hides(palm, p, cal, 3));
    assert(!hides(palm, p, cal, UINT64_MAX)); // position in the future
    p.tipUs = 0;
    p.positionUs = UINT64_MAX;
    assert(!hides(palm, p, cal, 2)); // tip newer than geometry across wrap
}

void geometry() {
    auto t = palm;
    --t.major;
    assert(!hides(t));
    t = palm;
    ++t.x;
    assert(!hides(t));
    t = palm;
    ++t.y;
    assert(!hides(t));
    assert(hides({1, 700, 1200, 4000, true})); // opposite quadrant
    assert(!hides({1, 1000, 999, 4000, true})); // beyond vertical radius
    const PalmCalibration full{65535, 65535, 65535, 1, 1, true, 1};
    const PalmPen corner{0, 65535, 0, 0, true, true, true, true, 1};
    assert(hides({0, 65535, 65535, 65535, true}, corner, full, 0));
    assert(hides({0, 0, 0, 65535, true}, corner, full, 0));
    assert(!hides({0, 65535, 0, 65535, true}, corner, full, 0)); // sum exceeds 64 bits
    assert(!hides({0, 65535, 65534, 65535, true}, corner, full, 0));
}

void writing() {
    PenPalm gate;
    PalmContact old = palm;
    old.tracking = 7;
    assert(!gate.frame(&old, 1, false, 99, nullptr, {}));
    const PalmContact finger{2, pen.x, pen.y, 1, true}, far{3, 50000, 60000, 65535, true};
    const PalmContact start[] = {old, palm, finger, far};
    assert(gate.frame(start, 4, false, 100, &pen, cal) == 2);
    // Reordering, footprint changes and motion must never cut off a drag.
    auto moved = palm;
    moved.tracking = finger.tracking;
    auto hidden = finger;
    hidden.tracking = palm.tracking;
    const PalmContact drag[] = {moved, far, old, hidden};
    assert(gate.frame(drag, 4, false, 100, &pen, cal) == 8);
    // Lifting the pen while a palm rests must not synthesize a new DOWN.
    assert(gate.frame(drag, 4, false, 110, nullptr, cal) == 8);
    assert(!gate.frame(nullptr, 0, false, 111, nullptr, cal));
    assert(!gate.frame(&palm, 1, false, 112, &pen, cal)); // stale, same token after lift
    auto fresh = pen;
    fresh.positionUs = fresh.tipUs = 112;
    assert(!gate.frame(&palm, 1, false, 112, &fresh, cal)); // already admitted
}

void handover() {
    PenFusion fusion;
    PenPalm gate;
    const FusionLimits ages{cal.positionAgeUs, cal.tipAgeUs, 4095};
    assert(!fusion.restart(1, 90, ages).count);
    assert(!fusion.pressure({1, 90, 90}, 512).count);
    assert(!fusion.pressure({1, 99, 99}, 1024).count);
    // The 95 us position matched the earlier pressure. A caller that only
    // remembered the latest pressure cannot certify a tip for this XY.
    const auto e = fusion.position({1, 95, 100}, {1000, 2000, true, true});
    assert(e.count == 1 && e.points[0].pressure == 8194);
    auto snapshot = pen;
    snapshot.tipUs = 99;
    assert(!hides(palm, snapshot));
    assert(gate.frame(&palm, 1, false, 100, &pen, cal) == 1);

    const auto lift = fusion.pressure({1, 99, 100}, 0); // tie revokes down
    assert(lift.count == 1 && !lift.points[0].tip());
    snapshot.tipDown = false;
    snapshot.positionUs = 99;
    PalmContact touches[] = {palm, palm, palm, palm};
    for (unsigned i = 0; i < 4; ++i) touches[i].tracking = i + 1;
    assert(gate.frame(touches, 2, false, 100, &snapshot, cal) == 1);

    // A pen change isn't a touch cancellation. Keep both prior decisions
    // while ignoring a delayed snapshot whose times still look current.
    auto next = cal;
    next.generation = 2;
    assert(fusion.restart(2, 100, ages).count == 1);
    assert(!fusion.pressure({1, 100, 100}, 512).count);
    assert(gate.frame(touches, 3, false, 100, &pen, next) == 1);
    snapshot = pen;
    snapshot.generation = 2;
    snapshot.positionUs = snapshot.tipUs = 100;
    assert(!hides(palm, snapshot, cal));
    assert(!fusion.pressure({2, 100, 100}, 512).count);
    const auto fresh = fusion.position({2, 100, 100}, {1000, 2000, true, true});
    assert(fresh.count == 1 && fresh.points[0].tip());
    assert(gate.frame(touches, 4, false, 100, &snapshot, next) == 9);
}

void lifetime() {
    PenPalm gate;
    PalmContact t = palm;
    t.tracking = UINT32_MAX;
    assert(gate.frame(&t, 1, false, 100, &pen, cal) == 1);
    t.tracking = 0;
    assert(!gate.frame(&t, 1, false, 100, nullptr, cal)); // replacement at wrap
    assert(!gate.frame(&t, 1, false, 100, &pen, cal));
    assert(!gate.frame(&t, 1, true, 100, &pen, cal));
    assert(gate.frame(&t, 1, false, 100, &pen, cal) == 1);
    assert(!gate.frame(&t, 1, true, 100, &pen, cal));
    assert(!gate.frame(&t, 1, false, 100, nullptr, cal));

    PalmContact all[10]{};
    for (unsigned i = 0; i < 10; ++i) {
        all[i] = palm;
        all[i].tracking = i;
    }
    assert(gate.frame(all, 10, false, 100, &pen, cal) == 0x3fe);
    assert(!gate.frame(nullptr, 10, false, 100, &pen, cal));
    assert(gate.frame(all, 10, false, 100, &pen, cal) == 0x3ff);
    assert(!gate.frame(all, 11, false, 100, &pen, cal));
    assert(!gate.frame(all, 10, false, 100, nullptr, cal));
    all[9] = all[0];
    assert(!gate.frame(all, 10, false, 100, &pen, cal));
    assert(gate.frame(all, 1, false, 100, &pen, cal) == 1);
}
} // namespace

int main() {
    verification();
    timing();
    geometry();
    writing();
    handover();
    lifetime();
    std::puts("PASS epalm_host");
}
