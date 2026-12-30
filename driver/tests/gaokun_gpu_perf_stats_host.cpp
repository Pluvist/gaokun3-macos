// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "../gpu/native/GaokunGpuPerfStats.h"
#include <cassert>
#include <cstdio>

using namespace gaokun::perfstats;

static void counterWindows() {
    using namespace gaokun::dcvs;
    // The low words of XO, busy and CP all wrap in the first interval.
    constexpr uint64_t nearWrap = UINT32_MAX - 1000ULL;
    Reading r{{nearWrap, nearWrap, nearWrap, 0, 10}, 100000ULL};
    ReadingWindow win{};
    win.record(r, true);
    Tracker tracker{};
    Snapshot s{};
    assert(tracker.observe({}, r.us, 0, 0, 0, s, true));
    const auto tick = [&](uint64_t us, uint64_t active, bool early = false, uint64_t skew = 0) {
        const auto ticks = us * 192 / 10;
        r.us += us;
        r.c.xo += ticks;
        r.c.cp += ticks * 10;
        r.c.busy += active;
        r.c.skew = skew;
        const auto *ref = win.reference(r.us, true);
        assert(ref == (early ? &win.prev : &win.cur));
        unsigned pct = 0;
        assert(loadPct(*ref, r, pct, true));
        const auto u = Utilization::interval(win.cur, r, true);
        assert(u.count == ticks && u.sum == active * 100);
        win.record(r, true);
        return tracker.observe(u, r.us, 0, 0, 0, s);
    };
    // 50 ms busy + 450 ms idle. Early wakes reuse a 52/55 ms DCVS
    // reference pair but must not count that first burst three times.
    assert(!tick(50000, 960000));
    assert(win.canEarlyWake(50000, true));
    assert(!tick(2000, 0, true));
    assert(!tick(3000, 0, true));
    for (unsigned i = 0; i < 8; ++i) assert(!tick(50000, 0));
    assert(tick(45000, 0) && s.utilValid && s.deviceUtilPct == 10);
    // A wake just beyond the publish boundary cannot import prior activity.
    for (unsigned i = 0; i < 9; ++i) assert(!tick(50000, 0));
    assert(tick(50000, 960000) && s.deviceUtilPct == 10);
    assert(!tick(2000, 0, true));
    assert(tracker.windowCount == 38400 && tracker.windowSum == 0);
    // Sub-percent work survives truncation in loadPct; true idle stays 0%.
    assert(tick(498000, 1) && s.utilValid && s.deviceUtilPct == 1);
    assert(tick(500000, 0) && s.utilValid && s.deviceUtilPct == 0);

    // A full counter rollback, rejected reference pair or impossible tail
    // must never be treated as modular work. Midpoint skew is bounded.
    auto b = r;
    b.us += 2000;
    b.c.xo += 38400;
    b.c.busy += 38401;
    assert(!Utilization::interval(r, b, true).count);
    b.c.skew = 2;
    auto u = Utilization::interval(r, b, true);
    assert(u.count == 38400 && u.sum == 3840100);
    assert(Tracker::computeWindowAvg(u.sum, u.count) == 100);
    assert(!Utilization::interval(r, b, false).count);
    b.c.busy = r.c.busy - 1;
    assert(!Utilization::interval(r, b, true).count);
    b.c.busy = r.c.busy;
    b.c.xo = r.c.xo + 39000;
    assert(Utilization::interval(r, b, true).count == 39000);
    b.c.xo = r.c.xo + 40000;
    assert(!Utilization::interval(r, b, true).count);
    b.c.xo = 1;
    assert(!Utilization::interval(r, b, true).count);

    // Each middle busy read is 400 us early within an 800 us XO bracket.
    // The next delta compensates it exactly. Per-tail clipping reports 99%.
    const auto start = r.c;
    for (unsigned i = 0; i < 10; ++i) {
        assert(!tick(46000, 883200, false, 20));
        assert(!tick(2000, 38400 - 7680, true, 15360));
        assert(tick(2000, 38400 + 7680, true, 20) == (i == 9));
    }
    assert(r.c.busy - start.busy == 9600000 && r.c.xo - start.xo == 9600000);
    assert(s.utilValid && s.deviceUtilPct == 100 && !tracker.windowCount);

    // The full pair still advances relative to prev even as the last three
    // short tails each roll back. Expire the published value on miss three.
    for (unsigned i = 0; i < kMaxInvalidHold; ++i) {
        r.us += 2000;
        r.c.xo += 38400;
        r.c.cp += 384000;
        --r.c.busy;
        unsigned pct = 0;
        const auto *ref = win.reference(r.us, true);
        assert(ref == &win.prev && loadPct(*ref, r, pct, true));
        const auto tail = Utilization::interval(win.cur, r, true);
        assert(!tail.count);
        win.record(r, true);
        assert(tracker.observe(tail, r.us, 0, 0, 0, s) == (i + 1 == kMaxInvalidHold));
    }
    assert(!s.utilValid && !s.deviceUtilPct && !tracker.windowCount && !tracker.windowSum);
    assert(!tick(2000, 0, true));
    assert(tick(498000, 0) && s.utilValid && !s.deviceUtilPct);
    assert(!win.reference(r.us + kInvalidExpireUs, true));
    assert(tracker.observe({}, r.us + kInvalidExpireUs, 0, 0, 0, s));
    assert(!s.utilValid);
}

static void discontinuities() {
    Tracker t{};
    Snapshot s{};
    assert(t.observe(0, false, 1000000, 0, 0, 0, s));
    assert(!t.observe(100, true, 1100000, 0, 0, 0, s));
    assert(t.observe(0, true, 1600000, 0, 0, 0, s));
    assert(s.utilValid && s.deviceUtilPct == 0);
    assert(!t.observe(100, true, 1700000, 0, 0, 0, s));
    assert(t.observe(8, true, 1700000 + kInvalidExpireUs, 0, 0, 0, s));
    assert(s.utilValid && s.deviceUtilPct == 8);
    assert(!t.observe(100, true, 3300000, 0, 0, 0, s));
    assert(t.observe(0, false, 5, 0, 0, 0, s));
    assert(!s.utilValid && !t.windowCount && !t.invalidStreak);
    assert(!t.observe(6, true, 500004, 0, 0, 0, s));
    assert(t.observe(8, true, 500005, 0, 0, 0, s));
    assert(s.utilValid && s.deviceUtilPct == 7);
    assert(t.observe(90, true, UINT64_MAX - 1, 0, 0, UINT32_MAX, s));
    assert(t.observe(3, true, 0, 0, 0, 0, s));
    assert(s.utilValid && s.deviceUtilPct == 3 && s.recoveryCount == 0);
    assert(Tracker::computeWindowAvg(UINT64_MAX, UINT32_MAX) == 100);
    // Saturation must not wrap a weighted count back to zero.
    assert(!t.observe(Utilization{UINT64_MAX, UINT32_MAX - 1}, 1, 0, 0, 0, s));
    assert(!t.observe(Utilization{0, 2}, 2, 0, 0, 0, s));
    assert(t.windowCount == UINT32_MAX - 1 && t.windowSum == uint64_t(UINT32_MAX - 1) * 100);
    assert(t.observe(Utilization{0, 1}, 3, 0, 0, 0, s, true));
    assert(s.utilValid && s.deviceUtilPct == 100 && !t.windowCount && !t.windowSum);
}

int main() {
    counterWindows();
    discontinuities();
    // 1. Initial publish before any GMU sample omits utilization (utilValid=false)
    //    while still publishing pool memory and recovery count.
    Tracker tr{};
    Snapshot s{};
    assert(tr.observe(0, false, 0ULL, 128, 512ULL << 20, 0, s, true));
    assert(!s.utilValid && s.deviceUtilPct == 0);
    assert(s.inUseBytes == (128ULL << 20) && s.allocBytes == (512ULL << 20) && s.recoveryCount == 0);

    // 2. Valid GMU sample clamps >100 to 100 and lifts allocBytes when inUse > poolBytes.
    assert(tr.observe(155, true, 600000ULL, 900, 512ULL << 20, 3, s, false));
    assert(s.utilValid && s.deviceUtilPct == 100);
    assert(s.inUseBytes == (900ULL << 20) && s.allocBytes == s.inUseBytes && s.recoveryCount == 3);

    // 3. Throttle suppresses redundant IORegistry updates inside 500 ms while
    //    integrating ALL valid samples across the window: [85, 88] -> 87%.
    assert(!tr.observe(85, true, 900000ULL, 128, 512ULL << 20, 3, s, false));
    assert(tr.observe(88, true, 1100000ULL, 128, 512ULL << 20, 3, s, false));
    assert(s.utilValid && s.deviceUtilPct == 87 && tr.windowCount == 0 && tr.windowSum == 0);

    // 4. Burst-then-idle aliasing regression: [40, 35, 30, 0] across 500 ms MUST
    //    publish 26% (exact rounded mean 105/4), NEVER alias to 0% on the trailing idle tick!
    assert(!tr.observe(40, true, 1225000ULL, 128, 512ULL << 20, 3, s, false));
    assert(!tr.observe(35, true, 1350000ULL, 128, 512ULL << 20, 3, s, false));
    assert(!tr.observe(30, true, 1475000ULL, 128, 512ULL << 20, 3, s, false));
    assert(tr.observe(0, true, 1600000ULL, 128, 512ULL << 20, 3, s, false));
    assert(s.utilValid && s.deviceUtilPct == 26 && tr.windowCount == 0 && tr.windowSum == 0);

    // 5. Small non-zero hardware activity floor: [0, 0, 0, 1] -> 1% (not truncated to 0%).
    assert(!tr.observe(0, true, 1725000ULL, 128, 512ULL << 20, 3, s, false));
    assert(!tr.observe(0, true, 1850000ULL, 128, 512ULL << 20, 3, s, false));
    assert(!tr.observe(0, true, 1975000ULL, 128, 512ULL << 20, 3, s, false));
    assert(tr.observe(1, true, 2100000ULL, 128, 512ULL << 20, 3, s, false));
    assert(s.utilValid && s.deviceUtilPct == 1);

    // 6. True idle window: [0, 0, 0, 0] -> 0% (accumulators cleanly reset on publish).
    assert(!tr.observe(0, true, 2225000ULL, 128, 512ULL << 20, 3, s, false));
    assert(!tr.observe(0, true, 2350000ULL, 128, 512ULL << 20, 3, s, false));
    assert(!tr.observe(0, true, 2475000ULL, 128, 512ULL << 20, 3, s, false));
    assert(tr.observe(0, true, 2600000ULL, 128, 512ULL << 20, 3, s, false));
    assert(s.utilValid && s.deviceUtilPct == 0);

    // 7. Partial-window valid samples followed by 1 transient invalid at 500 ms boundary:
    //    [40, 35, invalid] -> publishes real window mean 38% (not stale 0% from prior window).
    assert(!tr.observe(40, true, 2750000ULL, 128, 512ULL << 20, 3, s, false));
    assert(!tr.observe(35, true, 2900000ULL, 128, 512ULL << 20, 3, s, false));
    assert(tr.observe(101, false, 3100000ULL, 128, 512ULL << 20, 3, s, false));
    assert(s.utilValid && s.deviceUtilPct == 38 && tr.windowCount == 0 && tr.windowSum == 0);

    // 8. Bounded invalid-sample expiry by consecutive count (kMaxInvalidHold = 3):
    //    miss 1 already occurred at 3100000; miss 2 at the next +500 ms boundary
    //    (with windowCount == 0) holds lastUtilPct == 38%; miss 3 immediately expires
    //    utilValid -> false (bypassing throttle and clearing accumulators).
    assert(tr.observe(101, false, 3600000ULL, 128, 512ULL << 20, 3, s, false));
    assert(s.utilValid && s.deviceUtilPct == 38 && tr.windowCount == 0);
    assert(tr.observe(101, false, 3650000ULL, 128, 512ULL << 20, 3, s, false));
    assert(!s.utilValid && s.deviceUtilPct == 0 && tr.windowCount == 0 && tr.windowSum == 0);

    // 9. Clean recovery on next valid sample once throttle window opens (no stale sum).
    assert(tr.observe(42, true, 4200000ULL, 256, 512ULL << 20, 4, s, false));
    assert(s.utilValid && s.deviceUtilPct == 42 && s.recoveryCount == 4);

    // 10. Mid-window force=true flushes accumulated valid samples cleanly.
    assert(!tr.observe(20, true, 4300000ULL, 256, 512ULL << 20, 4, s, false));
    assert(tr.observe(60, true, 4400000ULL, 256, 512ULL << 20, 4, s, true));
    assert(s.utilValid && s.deviceUtilPct == 40 && tr.windowCount == 0 && tr.windowSum == 0);

    // 11. Bounded invalid-sample expiry by wall age (>= kInvalidExpireUs = 1.5 s)
    //     even on a single slow invalid poll (also clears any partial accumulator).
    assert(!tr.observe(90, true, 4500000ULL, 256, 512ULL << 20, 4, s, false));
    assert(tr.observe(101, false, 4500000ULL + kInvalidExpireUs, 256, 512ULL << 20, 4, s, false));
    assert(!s.utilValid && s.deviceUtilPct == 0 && tr.windowCount == 0 && tr.windowSum == 0);

    // 12. Direct helper boundary checks (empty, 13-sample 36 ms non-zero floor, full clamp).
    assert(Tracker::computeWindowAvg(0ULL, 0u) == 0u);
    assert(Tracker::computeWindowAvg(0ULL, 13u) == 0u);
    assert(Tracker::computeWindowAvg(1ULL, 13u) == 1u);
    assert(Tracker::computeWindowAvg(1300ULL, 13u) == 100u);
    assert(Tracker::computeWindowAvg(2000ULL, 13u) == 100u);

    puts("PASS gaokun_gpu_perf_stats_host");
    return 0;
}
