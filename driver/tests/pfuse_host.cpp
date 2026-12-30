// SPDX-License-Identifier: BSD-2-Clause-Patent
// clang++ -std=c++17 -O2 tests/pfuse_host.cpp -o pfuse_host
#include "../board/gaokun3/native/GaokunPenFusion.h"
#include <cassert>
#include <cstdio>

namespace {
using namespace gkpen;
constexpr FusionLimits limits{9000, 17000, 4095}; // synthetic, not a driver policy
constexpr PenPosition a{0, 65535, true, true}, b{65535, 0, true, true};
constexpr PenPosition away{123, 456, false, true}, bad{123, 456, true, false};

void none(PenEvents e) { assert(e.count == 0); }
void check(PenPoint p, PenPosition xy, unsigned pressure, bool inRange = true) {
    assert(p.x == xy.x && p.y == xy.y && p.inRange == inRange);
    assert(p.pressure == pressure && p.tip() == (pressure != 0));
    assert(!p.tip() || p.inRange);
}
void one(PenEvents e, PenPosition xy, unsigned pressure, bool inRange = true) {
    assert(e.count == 1);
    check(e.points[0], xy, pressure, inRange);
}

void transitions() {
    PenFusion f{};
    none(f.position({1, 0, 0}, a));
    none(f.restart(1, 0, limits));
    none(f.pressure({1, 0, 0}, 4095));
    none(f.position({1, 0, 0}, bad));       // cannot invent a location
    one(f.position({1, 1, 1}, a), a, 0);   // pending pressure cleared
    none(f.pressure({1, 2, 2}, 4095));
    none(f.pressure({1, 3, 3}, 1));
    one(f.position({1, 3, 3}, b), b, 16);  // latest sample, no extra motion
    one(f.position({1, 4, 4}, a), a, 16);
    one(f.pressure({1, 5, 5}, 0), a, 0);   // tip up before next position
    none(f.pressure({1, 6, 6}, 0));
    none(f.pressure({1, 7, 7}, 4095));
    one(f.position({1, 8, 8}, b), b, 65535);
    one(f.pressure({1, 9, 9}, 4096), b, 0);
    one(f.position({1, 10, 10}, away), b, 0, false);
    none(f.position({1, 11, 11}, away));
    none(f.pressure({1, 12, 12}, 4095));
    one(f.position({1, 13, 13}, a), a, 65535);
    one(f.position({1, 14, 14}, bad), a, 0, false);
    one(f.position({1, 15, 15}, b), b, 0);
    one(f.disconnect(1), b, 0, false);
    none(f.disconnect(1));
}

void epochs() {
    PenFusion f{};
    constexpr FusionLimits missing[] = {{0, 1, 1}, {1, 0, 1}, {1, 1, 0}};
    for (FusionLimits invalid : missing) {
        PenFusion disabled{};
        none(disabled.restart(1, 0, invalid));
        none(disabled.pressure({1, 0, 0}, 1));
        none(disabled.position({1, 0, 0}, a));
    }
    none(f.restart(1, 100, limits));
    none(f.pressure({1, 99, 100}, 1));     // captured before start
    none(f.position({1, 99, 100}, a));
    none(f.pressure({1, 100, 100}, 4095));
    one(f.position({1, 100, 100}, a), a, 65535);
    one(f.restart(2, 10, limits), a, 0, false);
    none(f.pressure({1, 200, 200}, 4095));
    none(f.position({1, 200, 200}, b));
    one(f.position({2, 10, 10}, b), b, 0);
    none(f.disconnect(1));
    none(f.restart(1, 0, limits));
    none(f.poll(1, UINT64_MAX));
    none(f.pressure({2, 11, 11}, 4095));
    one(f.position({2, 11, 11}, a), a, 65535);
    one(f.pressure({2, 5, 5}, 1), a, 0, false); // dispatch clock regressed
    none(f.position({2, 12, 12}, b));
    none(f.restart(2, 12, limits));              // no token reuse
    none(f.position({2, 13, 13}, a));
    none(f.restart(3, 0, limits));
    one(f.position({3, 0, 0}, a), a, 0);
    none(f.pressure({3, 1, 1}, 4095));
    one(f.position({3, 2, 2}, b), b, 65535);
    one(f.disconnect(3), b, 0, false);
    none(f.position({3, 3, 3}, a));
    none(f.pressure({3, 4, 4}, 4095));
}

void freshness() {
    PenFusion f{};
    none(f.restart(1, 0, {10, 6, 1}));
    none(f.pressure({1, 0, 7}, 1));       // old on arrival
    none(f.position({1, 0, 11}, a));
    one(f.position({1, 11, 11}, b), b, 0);
    none(f.pressure({1, 10, 12}, 1));     // independent source ordering
    one(f.position({1, 12, 16}, a), a, 65535);
    none(f.pressure({1, 9, 16}, 0));
    none(f.position({1, 11, 16}, away));
    none(f.position({1, 12, 16}, b));     // duplicate
    none(f.pressure({1, 17, 16}, 0));     // future
    none(f.position({1, 17, 16}, bad));
    one(f.poll(1, 17), a, 0);            // age from capture, not dispatch
    none(f.poll(1, 22));
    one(f.poll(1, 23), a, 0, false);
    none(f.poll(1, 24));
    none(f.pressure({1, 22, 24}, 1));     // before gap
    none(f.position({1, 22, 24}, a));
    one(f.position({1, 24, 24}, b), b, 0);
    none(f.pressure({1, 26, 26}, 1));
    one(f.position({1, 25, 26}, a), a, 0); // no backdating a tip
    one(f.position({1, 27, 27}, a), a, 65535);
    one(f.pressure({1, 28, 28}, 0), a, 0);
    none(f.pressure({1, 27, 29}, 1));
    one(f.position({1, 30, 30}, b), b, 0);
    none(f.pressure({1, 31, 31}, 1));
    one(f.position({1, 32, 32}, a), a, 65535);
    auto pair = f.position({1, 38, 38}, b);
    assert(pair.count == 2);
    check(pair.points[0], a, 0);          // pressure timed out first
    check(pair.points[1], b, 0);
    pair = f.position({1, 49, 49}, a);
    assert(pair.count == 2);
    check(pair.points[0], b, 0, false);   // XY timed out first
    check(pair.points[1], a, 0);
    none(f.restart(0, 0, limits));
    one(f.restart(2, UINT64_MAX - 10, {10, 10, 1}), a, 0, false);
    none(f.pressure({2, UINT64_MAX - 10, UINT64_MAX - 10}, 1));
    one(f.position({2, UINT64_MAX, UINT64_MAX}, a), a, 65535);
    one(f.poll(2, 0), a, 0, false);      // wrap must not revive stale pressure
}

void pressureRange(uint16_t max) {
    PenFusion f{};
    none(f.restart(1, 0, {1, 1, max}));
    unsigned last = 0;
    for (unsigned raw = 0; raw <= max; ++raw) {
        none(f.pressure({1, raw, raw}, uint16_t(raw)));
        auto out = f.position({1, raw, raw}, a);
        assert(out.count == 1);
        const auto p = out.points[0];
        assert(p.tip() == (raw != 0) && (!raw || p.pressure > last));
        assert(p.pressure == (uint64_t(raw) * 65535 + max / 2u) / max);
        last = p.pressure;
    }
    assert(last == 65535);
}

void overtaking() {
    PenFusion f{};
    none(f.restart(1, 0, limits));
    for (unsigned i = 0; i < 2000; ++i) {
        const uint64_t now = 100 + 8330ull * i;
        none(f.pressure({1, now, now}, i % 2 ? 4095 : 1));
        PenPosition xy{uint16_t(i), 100, true, true};
        one(f.position({1, now - 100, now}, xy), xy, i == 0 ? 0 : i % 2 ? 16 : 65535);
    }
    PenFusion delayed{};
    none(delayed.restart(1, 0, {20, 6, 1}));
    none(delayed.pressure({1, 0, 0}, 1));
    none(delayed.pressure({1, 5, 5}, 1));
    one(delayed.position({1, 4, 7}, a), a, 0); // previous pressure already expired
    one(delayed.position({1, 6, 7}, b), b, 65535);
    one(delayed.pressure({1, 8, 8}, 0), b, 0);
    none(delayed.pressure({1, 9, 9}, 1));
    one(delayed.position({1, 7, 9}, a), a, 0); // zero also cleared history
}

void tiedReleases() {
    // Equal capture times can survive microsecond conversion. Revocation
    // takes precedence over a positive sample, including during cold start.
    for (unsigned i = 0; i < 4; ++i) {
        PenFusion f{};
        none(f.restart(1, 100, limits));
        none(f.pressure({1, 100, 100}, 4095));
        one(f.position({1, 100, 100}, a), a, 65535);
        const auto end = [&](uint64_t now) {
            const FusionTime t{1, 100, now};
            return i < 2 ? f.pressure(t, i ? 4096 : 0) : f.position(t, i == 2 ? away : bad);
        };
        one(end(101), a, 0, i < 2);
        none(end(102));
        none(f.pressure({1, 100, 102}, 4095));
        none(f.position({1, 100, 102}, b));
        one(f.position({1, 3140, 3140}, b), b, 0);
        none(f.pressure({1, 4000, 4000}, 1));
        none(end(4001));
        one(f.position({1, 8430, 8430}, a), a, 16);
    }
    PenFusion f{};
    none(f.restart(1, 0, limits));
    none(f.pressure({1, 0, 0}, 1));
    none(f.pressure({1, 0, 0}, 0));
    one(f.position({1, 0, 0}, a), a, 0);
    one(f.position({1, 1, 1}, away), a, 0, false);
    none(f.pressure({1, 2, 2}, 1));
    none(f.position({1, 1, 3}, away)); // duplicate leave cannot erase new IF0
    one(f.position({1, 3, 3}, b), b, 16);
}

void pressureGap() {
    PenFusion f{};
    none(f.restart(1, 0, limits));
    // Synthetic burst with 10 and 17 ms spacing, then 50 ms of IF0 silence.
    // Independent positions continue throughout, so only the tip should lift.
    constexpr uint64_t packets[] = {0, 10000, 27000, 77000};
    unsigned next = 0;
    for (uint64_t us = 0; us <= 83300; us += 8330) {
        if (next < 4 && packets[next] <= us) {
            const auto t = packets[next++];
            none(f.pressure({1, t, t}, 1));
        }
        if (us == 49980) {
            none(f.poll(1, 44000));
            one(f.poll(1, 44001), a, 0);
        }
        one(f.position({1, us, us}, a), a, us <= 44000 || us >= 77000 ? 16 : 0);
    }
    one(f.disconnect(1), a, 0, false);
}

// Synthetic trajectories, no assumption about IF0 rate. EGoTouchRev
// docs/linux_port_status.md section 3.3 observed 120 Hz frames and slave
// interrupts separated by about 3040/5290 us. Exercise both schedules,
// without assuming every slave interrupt contains verified pen geometry.
void motion(bool alternating) {
    PenFusion f{};
    none(f.restart(1, 0, limits));
    uint64_t us = 0;
    for (unsigned i = 0; i < 65536; ++i) {
        const unsigned stride = alternating ? 4u : 2u;
        const unsigned packet = i / stride;
        if (i % stride == 0) none(f.pressure({1, us, us}, packet % 2 ? 4095 : 1));
        PenPosition xy{uint16_t(i), uint16_t(65535 - i), true, true};
        one(f.position({1, us, us}, xy), xy, packet % 2 ? 65535 : 16);
        // Late packets and stale positions must not affect the next movement.
        if (packet) {
            const uint64_t previous = (packet - 1u) * 16660ull;
            none(f.pressure({1, previous, us}, 0));
            none(f.position({1, previous, us}, away));
        }
        us += alternating ? (i % 2 ? 5290 : 3040) : 8330;
    }
    one(f.poll(1, us + 9001), b, 0, false);
    none(f.poll(1, us + 18002));
}
} // namespace

int main() {
    transitions();
    epochs();
    freshness();
    overtaking();
    tiedReleases();
    pressureGap();
    pressureRange(4095);
    pressureRange(16382);
    pressureRange(65535);
    motion(false);
    motion(true);
    std::printf("pfuse_host passed: 131072 positions + 2000 delayed, state %zu bytes\n",
                sizeof(gkpen::PenFusion));
}
