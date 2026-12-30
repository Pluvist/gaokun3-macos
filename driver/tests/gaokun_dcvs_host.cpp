// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "../gpu/native/GaokunDcvs.h"
#include <cassert>
#include <cstdio>

// Existing ladder traces publish and sample in the same microsecond.
// Exercise asynchronous events separately below.
struct InstantTrace : gaokun::dcvs::Policy {
    gaokun::dcvs::Decision step(unsigned level, uint64_t now, bool demand, unsigned busy,
                                unsigned mask, int peak, bool valid, bool input=false,
                                const gaokun::dcvs::FrameSample &frame={}) {
        return Policy::step(level,now,{demand ? now : 0,input ? now : 0},busy,mask,peak,valid,
                            gaokun::dcvs::Trend::Normal,frame);
    }
};

int main() {
    using namespace gaokun::dcvs;
    const Reading a{{960000,40000000,480000,10,12},50000};
    Reading b{{1920000,60000000,1200000,10,16},100000};
    unsigned pct=0;
    assert(loadPct(a,b,pct) && pct==75);
    b.c.cp=100000;
    assert(!loadPct(a,b,pct)); // unrelated rollback
    b.c.table=17;
    assert(!loadPct(a,b,pct)); // WPTR posted, switch still queued
    b.c.observeTable(12);
    assert(!loadPct(a,b,pct)); // already retired before the interval
    b.c.observeTable(15);
    b.c.observeTable(18);
    assert(b.c.table==18 && b.c.retired==15);
    assert(loadPct(a,b,pct) && pct==75); // two newer switches still queued
    b.c.retired=0;
    b.c.table=15;
    assert(loadPct(a,b,pct) && pct==75);
    Reading c{{2880000,53000,1920000,19,20},150000};
    assert(loadPct(b,c,pct) && pct==75);
    b.c.table=17;
    c.c.table=21;
    assert(loadPct(b,c,pct)); // queued at b, retired before c
    {
        // From an A690 trace. The table-3706 IB straddles the sample.
        // Its tail is too large for a second reset, but the delta fits.
        Reading start{{960000,32000000,480000,0,3703},50000};
        start.c.observeTable(3703,3703);
        Reading mid{{1920000,3669163,1200000,0,3705},100000};
        mid.c.observeTable(3704,3706);
        mid.c.observeTable(3706,3706);
        assert(start.c.confirmsReset(3703) && mid.c.confirmsReset(3706));
        assert(loadPct(start,mid,pct) && pct==75);
        Reading end{{2900104,36339340,2108913,0,3713},151047};
        end.c.observeTable(3706,3706);
        assert(end.c.confirmsReset(3706) && loadPct(mid,end,pct) && pct==92);
        auto stale = end.c;
        stale.observeTable(3708,3706);
        assert(!stale.confirmsReset(3706)); // stale marker after a newer retirement
        end.c.cp=1;
        assert(!loadPct(mid,end,pct)); // only the timestamp advanced
        end.c.cp=mid.c.cp+36000000;
        assert(!loadPct(mid,end,pct)); // impossible cycle delta
        end.c.cp=mid.c.cp+1;
        end.c.resetFence=3704;
        assert(!loadPct(mid,end,pct));

        Reading pending{{1920000,100000,1200000,0,3703},100000};
        pending.c.observeTable(3703,3703);
        pending.c.observeTable(3704,3703);
        assert(pending.c.confirmsReset(3703) && !loadPct(start,pending,pct));
        assert(!pending.c.confirmsReset(3704)); // no matching marker observed
        pending.c.observeTable(3704,3704);
        assert(pending.c.confirmsReset(3704) && loadPct(start,pending,pct));
        pending.c.cp=0;
        assert(!loadPct(start,pending,pct));
        pending.c.cp=35000000;
        assert(!loadPct(start,pending,pct));
        pending.c.observeTable(3705,3705);
        assert(!pending.c.confirmsReset(3705)); // skipped an unfinished submission
        pending.c.done=UINT32_MAX;
        pending.c.observeTable(UINT32_MAX,UINT32_MAX);
        assert(pending.c.confirmsReset(UINT32_MAX));
    }
    b.c.cp=0;
    b.c.table=15;
    assert(!loadPct(a,b,pct));
    b.c.cp=35000000;
    assert(!loadPct(a,b,pct)); // implausible post-reset clock
    b.c.cp=100000;
    b.c.done=11;
    assert(!loadPct(a,b,pct));
    b.c.done=16;
    b.c.busy=1440001;
    assert(!loadPct(a,b,pct));
    b.c.busy=479999;
    assert(!loadPct(a,b,pct));
    b.c.busy=1200000;
    b.c.xo=1800000;
    assert(!loadPct(a,b,pct));
    b.c.xo=1920000;
    b.us=a.us;
    assert(!loadPct(a,b,pct));
    Qualification check{};
    assert(!check.observe(true,true));
    assert(!check.observe(true,false));
    assert(!check.observe(false,true));
    assert(!check.observe(true,false));
    assert(!check.observe(true,false));
    assert(!check.observe(true,false));
    assert(check.observe(true,true));
    assert(!check.observe(false,false));
    assert(!check.observe(true,false));
    assert(!check.observe(true,true));
    assert(check.observe(true,false));
    InstantTrace policy{};
    assert(policy.step(1,50000,false,99,255,410,true).level==1);
    assert(policy.step(1,100000,true,30,255,410,true).level==4);
    assert(policy.step(4,150000,true,52,255,410,true).level==5);
    assert(policy.step(5,200000,true,75,255,410,true).level==6);
    assert(policy.step(6,250000,true,75,255,warm,true).level==4);
    assert(policy.step(4,270000,true,75,255,warmMid,true).level==3);
    assert(policy.step(3,300000,true,75,255,hot,true).level==1);
    assert(policy.step(1,350000,true,75,255,cool+1,true).level==1);
    assert(policy.step(1,400000,true,75,255,cool,true).level==5);
    assert(policy.step(5,450000,true,75,254,420,true).reason==Invalid);
    assert(policy.step(4,500000,true,75,255,420,false).level==1);
    assert(policy.step(1,510000,true,60,255,420,true).reason==Cooling);
    assert(policy.step(1,530000,true,60,255,420,true).reason==Cooling);
    assert(policy.step(1,550000,true,60,255,420,true).level==5);
    assert(policy.step(5,550000+idleUs,false,75,255,420,true).level==1);

    // Full 6-level ladder: micro-load wakes to Level 2 (410 MHz), progressive step-up,
    // full step-down 6->5->4->3->2->1 without hovering at Level 4, sustained low-load
    // hysteresis (no 1<->2 oscillation), and Warm non-escalation.
    InstantTrace burst{};
    uint64_t now=0;
    unsigned level=1;
    auto tick=[&](unsigned busy, bool demand=true, int temp=410, bool input=false) {
        now+=32000;
        level=burst.step(level,now,demand,busy,255,temp,true,input).level;
        return level;
    };
    // Micro-submit (<25% busy) wakes to Level 2 (410 MHz), not Level 4 (547 MHz).
    assert(tick(10)==2 && tick(30)==3 && tick(40)==4 && tick(75)==6);
    // Asymmetric step-down: 3 consecutive low samples per tier across ALL levels 6->5->4->3->2->1.
    assert(tick(41)==6 && tick(41)==6 && tick(42)==6); // reset at boundary 42%
    assert(tick(10)==6 && tick(10)==6 && tick(10)==5);
    assert(tick(31)==5 && tick(31)==5 && tick(32)==5); // reset at boundary 32%
    assert(tick(10)==5 && tick(10)==5 && tick(10)==4);
    // Regression: blinking cursor submitting every 32 ms (< idleUs) at 5% busy
    // must step all the way down 4 -> 3 -> 2 -> 1 (no Level 4 hover dead-zone!).
    assert(tick(5)==4 && tick(5)==4 && tick(5)==3);
    assert(tick(5)==3 && tick(5)==3 && tick(5)==2);
    assert(tick(5)==2 && tick(5)==2 && tick(5)==1);
    // Sustained low-load hysteresis: continuing light submits (<20% busy, no input)
    // must stay settled at floorLevel (1) instead of oscillating 1 <-> 2.
    assert(tick(5)==1 && tick(10)==1 && tick(19)==1);
    // Real sustained load >=20% promotes 1->2, and Warm (60.0 C) must NEVER bump Level 2 upward!
    assert(tick(20)==2);
    assert(tick(10,true,warm)==2);
    assert(tick(95,true,warm)==4); // heavy submit clamped at Warm cap 4
    assert(tick(95,true,warmMid)==3); // 62.5 C caps at Level 3
    assert(tick(95,true,hot)==1 && tick(95,true,cool+1)==1);
    assert(tick(95,false,cool)==1 && tick(95)==5 && tick(95)==6);
    assert(burst.step(level,now+idleUs-1,false,99,255,410,true).level==6);
    assert(burst.step(level,now+idleUs,false,99,255,410,true).level==1);

    // Regression: 10 s sustained 5% light stream (both 41 C and 60 C) must converge
    // monotonically to floorLevel (1) with ZERO steady-state 1 <-> 2 oscillation,
    // while user input, a real burst, or a post-idle fresh wake still boosts immediately.
    const int steadyTemps[2] = {410, warm};
    for (int temp : steadyTemps) {
        InstantTrace steady{};
        unsigned lv = 4, changes = 0;
        for (unsigned i = 1; i <= 312; ++i) {
            auto d = steady.step(lv, i * 32000ULL, true, 5, 255, temp, true);
            changes += d.level != lv;
            lv = d.level;
        }
        assert(lv == floorLevel && changes == 3); // only 4 -> 3 -> 2 -> 1, 0 oscillation!
        // User input wakes immediately even at 5% busy.
        auto inWake = steady.step(lv, 313 * 32000ULL, true, 5, 255, temp, true, true);
        assert(inWake.level == 2 && inWake.reason == Demand);
        lv = inWake.level;
        // Settle back to floorLevel (3 low samples at 5%).
        for (unsigned i = 314; i <= 316; ++i)
            lv = steady.step(lv, i * 32000ULL, true, 5, 255, temp, true).level;
        assert(lv == floorLevel);
        // Real burst (>=30% / >=60%) wakes immediately without input (clamped by Warm cap).
        auto midBurst = steady.step(lv, 317 * 32000ULL, true, 30, 255, temp, true);
        assert(midBurst.level == 4);
        // Return via Quiet (> idleUs) clears settledLow so a fresh submit wakes immediately.
        auto quiet = steady.step(midBurst.level, 317 * 32000ULL + idleUs, false, 0, 255, temp, true);
        assert(quiet.level == floorLevel && quiet.reason == Quiet);
        auto fresh = steady.step(quiet.level, 317 * 32000ULL + idleUs + 32000ULL, true, 5, 255, temp, true);
        assert(fresh.level == 2 && fresh.reason == Demand);
    }

    // Regression: active user input on the 3rd low-busy sample at L2 must NOT
    // drop L2 -> L1 on the input sample itself, and sustained input across 312
    // samples must stay smoothly at L2 without 2 <-> 1 oscillation; releasing
    // input still settles cleanly to L1, and thermal limits are never bypassed.
    {
        InstantTrace third{};
        assert(third.step(2, 36000ULL, true, 5, 255, 410, true, false).level == 2);
        assert(third.step(2, 72000ULL, true, 5, 255, 410, true, false).level == 2);
        auto onInput = third.step(2, 108000ULL, true, 5, 255, 410, true, true);
        assert(onInput.level == 2);
        // Thermal hot limit still forces floorLevel even when input=true.
        assert(third.step(2, 144000ULL, true, 5, 255, hot, true, true).level == floorLevel);
    }
    {
        InstantTrace touch{};
        unsigned lv = 4, changes = 0, inputDrops = 0;
        for (unsigned i = 1; i <= 312; ++i) {
            auto d = touch.step(lv, i * 32000ULL, true, 5, 255, 410, true, true);
            if (d.level != lv) ++changes;
            if (lv == 2 && d.level == floorLevel) ++inputDrops;
            lv = d.level;
        }
        assert(lv == 2 && changes == 2 && inputDrops == 0); // only 4 -> 3 -> 2, 0 drops to L1!
        // Releasing input while 5% stream continues settles cleanly to L1 and stays there.
        for (unsigned i = 313; i <= 325; ++i) {
            auto d = touch.step(lv, i * 32000ULL, true, 5, 255, 410, true, false);
            if (d.level != lv) ++changes;
            lv = d.level;
        }
        assert(lv == floorLevel && changes == 3); // one clean 2 -> 1 drop, then steady L1!
    }

    // M9 polls at 36 ms under load. A 0.1 C toggle at either boundary
    // formerly alternated HFI votes on every poll under sustained demand.
    const int boundaries[] = {warm, warmMid};
    for (int boundary : boundaries) {
        Policy thermal{};
        const unsigned cap = boundary == warm ? 4u : 3u;
        unsigned lv = 6, changes = 0;
        uint64_t t = 0;
        auto drive = [&](int peak) {
            t += 36000;
            auto d = thermal.step(lv,t,{t,0},95,255,peak,true);
            changes += d.level != lv;
            lv = d.level;
            return lv;
        };
        for (unsigned i=0; i<277; ++i)
            assert(drive(boundary - int(i%2)) == cap);
        assert(changes == 1);
        assert(drive(boundary-1) == cap && drive(boundary-1) == cap);
        assert(drive(boundary-1) == (boundary == warm ? 6u : 4u));
        assert(drive(boundary) == cap);
        assert(drive(hot) == floorLevel && drive(cool+1) == floorLevel);
        assert(drive(cool) == 5);
    }

    // Leave the 62.5 C band before the 60 C band. A lower reading on
    // the third poll must not clear both limits in a single step.
    {
        Policy release{};
        assert(release.step(6,36000,{36000,0},95,255,warmMid,true).level == 3);
        assert(release.step(3,72000,{72000,0},95,255,624,true).level == 3);
        assert(release.step(3,108000,{108000,0},95,255,624,true).level == 3);
        assert(release.step(3,144000,{144000,0},95,255,599,true).level == 4);
        assert(release.step(4,180000,{180000,0},95,255,599,true).level == 4);
        assert(release.step(4,216000,{},95,255,599,true).level == 4);
        assert(release.step(4,252000,{252000,0},95,255,599,true).level == 6);
        assert(release.step(6,288000,{0,288000},95,255,hot,true).reason == Cooling);
    }

    // A light stream settles at 159 ms. The last submit at 150 ms goes
    // idle between the 259 and 309 ms polls, with no intervening Quiet.
    {
        Policy gap{};
        assert(gap.step(1,51000,{51000,0},5,255,410,true).level == 2);
        assert(gap.step(2,87000,{80000,0},5,255,410,true).level == 2);
        assert(gap.step(2,123000,{120000,0},5,255,410,true).level == 2);
        assert(gap.step(2,159000,{150000,0},5,255,410,true).level == 1);
        assert(gap.settledLow && !gap.wakeOnSubmit(159000,50000));
        assert(gap.step(1,209000,{},5,255,410,true).reason == Hold);
        assert(!gap.wakeOnSubmit(209000,50000));
        assert(gap.step(1,259000,{},5,255,410,true).reason == Hold);
        assert(gap.wakeOnSubmit(259000,50000));
        assert(!Activity::afterIdle(149999,gap.lastDemand));
        assert(!Activity::afterIdle(260000,gap.lastDemand)); // 110 ms stream
        assert(!Activity::afterIdle(269999,gap.lastDemand));
        assert(Activity::afterIdle(270000,gap.lastDemand));
        auto continuous = gap;
        assert(continuous.step(1,275000,{269999,0},5,255,410,true).level == 1);
        assert(!continuous.wakeOnSubmit(275000,50000));
        auto fresh = gap.step(1,275000,{275000,0},5,255,410,true);
        assert(fresh.reason == Demand && fresh.level == 2);
    }

    // Two-anchor ReadingWindow: early input/submit wakeups from the idle floor
    // must always resolve a valid [30 ms, 500 ms] CP counter baseline.
    ReadingWindow win{};
    assert(!win.canEarlyWake(50000, true));
    const Reading w0{{960000, 1000000, 100000, 10, 10}, 100000};
    win.record(w0, true);
    assert(!win.canEarlyWake(50000, true));
    assert(win.reference(110000, true) == nullptr);
    const Reading w1{{1920000, 2000000, 200000, 10, 12}, 150000};
    assert(win.reference(w1.us, true) == &win.cur);
    assert(loadPct(*win.reference(w1.us, true), w1, pct, true) && pct == 10);
    win.record(w1, true);
    assert(win.canEarlyWake(50000, true));
    // Early wakeup 2 ms after w1: cur is too close (2 ms < 30 ms), prev (w0) gives 52 ms.
    const Reading wEarly{{1958400, 2050000, 200000, 10, 12}, 152000};
    const Reading *refEarly = win.reference(wEarly.us, true);
    assert(refEarly == &win.prev && wEarly.us - refEarly->us == 52000);
    assert(loadPct(*refEarly, wEarly, pct, true) && pct == 10);
    win.record(wEarly, true);
    assert(win.prev.us == w0.us && win.cur.us == wEarly.us);
    // Repeated burst early wakeup 3 ms later still resolves cleanly against prev (55 ms).
    const Reading wBurst{{2016000, 2100000, 220000, 10, 13}, 155000};
    assert(win.reference(wBurst.us, true) == &win.prev);
    assert(loadPct(*win.reference(wBurst.us, true), wBurst, pct, true));
    win.record(wBurst, true);
    // Active 36 ms poll after early wake uses the fresh cur anchor (36 ms >= 30 ms).
    const Reading wActive{{2707200, 16000000, 670000, 10, 16}, 191000};
    assert(win.reference(wActive.us, true) == &win.cur);
    assert(loadPct(*win.reference(wActive.us, true), wActive, pct, true) && pct >= 60);
    win.record(wActive, true);
    assert(win.prev.us == wBurst.us && win.cur.us == wActive.us);
    // Guard aging: once prev + sleep would exceed maxDt (450 ms), disarm early wake.
    ReadingWindow aged{};
    aged.record({{960000, 1000000, 100000, 10, 10}, 100000}, true);
    aged.record({{8640000, 9000000, 200000, 10, 12}, 500000}, true);
    assert(aged.cur.us - aged.prev.us == 400000);
    assert(aged.canEarlyWake(50000, true));
    assert(!aged.canEarlyWake(51000, true));
    aged.reset();
    assert(!aged.canEarlyWake(50000, true) && aged.reference(600000, true) == nullptr);
    assert(pollIntervalMs(true, floorLevel, 0) == 50);
    assert(pollIntervalMs(true, 4, 0) == 36);
    assert(pollIntervalMs(true, 6, 3) == 200);
    assert(pollIntervalMs(false, floorLevel, 0) == 25);
    assert(pollIntervalMs(false, 4, 0) == 16);

    // Fresh demand: sweep both sources across the local thermal limits.
    // A generic +1 at 52% must not undo the direct L2 -> L4 promotion.
    {
        const int temps[] = {410, warm, warmMid, hot};
        const unsigned caps[] = {6, 4, 3, floorLevel};
        for (unsigned t = 0; t < 4; ++t) for (unsigned in = 0; in < 2; ++in) {
            for (unsigned lv = floorLevel; lv <= 6; ++lv) {
                unsigned prev = 0;
                for (unsigned busy = 0; busy <= 100; ++busy) {
                    Policy p{};
                    const Activity event{in ? 0u : 48000u, in ? 48000u : 0u};
                    const auto d = p.step(lv,50000,event,busy,255,temps[t],true);
                    assert(d.level >= floorLevel && d.level <= caps[t] && d.level >= prev);
                    if (t == 0 && lv == floorLevel)
                        assert(d.level == (busy >= 60 ? 5u : busy >= (in ? 15u : 25u) ? 4u : 2u));
                    if (t == 0 && lv == 2)
                        assert(d.level == (busy >= 40 ? 4u : busy >= 28 ? 3u : 2u));
                    if (t == 0 && lv == 4)
                        assert(d.level == (busy >= 75 ? 6u : busy >= 44 ? 5u : 4u));
                    prev = d.level;
                }
            }
        }
    }
    // M9: input wakes before the first frame. Two busy polls reach L5.
    // At 606 MHz the same work as 44% of 547 MHz gives 39% busy.
    {
        InstantTrace focus{};
        assert(focus.step(1,50000,true,0,255,410,true,true).level == 2);
        assert(focus.step(2,86000,true,52,255,410,true).level == 4);
        assert(focus.step(4,122000,true,44,255,410,true).level == 5);
        auto lv = focus.step(5,158000,true,39,255,410,true).level;
        assert(lv == 5);
        // A frame crossing poll boundaries can also give 3 lows then
        // a peak. Never keep re-voting L5 on that pattern.
        for (unsigned i = 1; i <= 64; ++i) {
            const auto d = focus.step(lv,158000 + 36000*i,true,i%4 ? 31 : 44,255,410,true);
            lv = d.level;
            assert(lv == (i < 3 ? 5u : 4u));
        }
        assert(focus.step(4,2500000,true,52,255,410,true).level == 5);
        assert(focus.step(5,2620000,false,99,255,410,true).reason == Quiet);
        assert(focus.step(1,2670000,true,15,255,410,true,true).level == 4);
    }
    {
        InstantTrace media{};
        assert(media.step(1,50000,true,10,255,410,true).level == 2);
        assert(media.step(2,86000,true,28,255,410,true).level == 2);
        assert(media.step(2,122000,true,28,255,410,true).level == 3);
    }

    // Interactive focus-switch regressions:
    // 1. Explicit user input from floorLevel wakes to L4 at >=15% busy (L2 below 15%)
    //    and still obeys thermal caps (warmMid -> L3).
    {
        InstantTrace wake{};
        auto lowIn = wake.step(floorLevel, 50000ULL, true, 14, 255, 410, true, true);
        assert(lowIn.level == 2 && lowIn.reason == Demand);
        InstantTrace wakeHi{};
        auto hiIn = wakeHi.step(floorLevel, 50000ULL, true, 15, 255, 410, true, true);
        assert(hiIn.level == 4 && hiIn.reason == Demand);
        InstantTrace wakeWarm{};
        auto warmIn = wakeWarm.step(floorLevel, 50000ULL, true, 15, 255, warmMid, true, true);
        assert(warmIn.level == 3 && warmIn.reason == Warm);
    }
    // 2. Direct L2 -> L4 promotion at >=40% busy (L2 -> L3 at 28..39%, hold below 28%)
    //    and monotonic 0..100% sweep across all levels and thermal caps (no 51/52 or 74/75 inversion).
    {
        InstantTrace climb{};
        assert(climb.step(2, 50000ULL, true, 27, 255, 410, true).level == 2);
        assert(climb.step(2, 86000ULL, true, 28, 255, 410, true).level == 3);
        assert(climb.step(2, 122000ULL, true, 40, 255, 410, true).level == 4);

        const int temps[] = {410, warm, warmMid, hot};
        const unsigned caps[] = {6u, 4u, 3u, floorLevel};
        for (size_t t = 0; t < 4; ++t) {
            for (unsigned lv = floorLevel; lv <= 6u; ++lv) {
                unsigned prev = 0u;
                for (unsigned busy = 0u; busy <= 100u; ++busy) {
                    InstantTrace fresh{};
                    auto d = fresh.step(lv, 50000ULL, true, busy, 255, temps[t], true);
                    assert(d.level <= caps[t]);
                    assert(d.level >= prev);
                    if (t == 0 && lv == 2u) {
                        if (busy < 28u) assert(d.level == 2u);
                        else if (busy < 40u) assert(d.level == 3u);
                        else assert(d.level == 4u); // covers 40..51, 51/52, 52..74, 74/75, 75..100
                    }
                    prev = d.level;
                }
            }
        }
    }
    // 3. Interleaved focus-switch L4 -> L5 promotion at >=44% busy (hold at 43%)
    //    with zero 4 <-> 5 oscillation when equivalent work scales down to 39% at L5.
    {
        InstantTrace focus{};
        const FrameSample budget{0u, 0u, 0u, 120u, true};
        assert(focus.step(4, 50000ULL, true, 43, 255, 410, true, false, budget).level == 4);
        auto up = focus.step(4, 86000ULL, true, 44, 255, 410, true, false, budget);
        assert(up.level == 5 && up.reason == Load);
        unsigned lv = up.level, changes = 0;
        for (unsigned i = 1; i <= 100; ++i) {
            auto d = focus.step(lv, 86000ULL + i * 36000ULL, true, 39, 255, 410, true, false, budget);
            changes += (d.level != lv);
            lv = d.level;
        }
        assert(lv == 5 && changes == 0);
        // 300 ms inter-click pause holds L5 (< kFrameIdleUs = 350 ms), while 350 ms returns to floor.
        assert(focus.step(lv, 86000ULL + 100 * 36000ULL + 300000ULL, false, 0, 255, 410, true, false, budget).level == 5);
        auto quiet = focus.step(lv, 86000ULL + 100 * 36000ULL + kFrameIdleUs, false, 0, 255, 410, true, false, budget);
        assert(quiet.level == floorLevel && quiet.reason == Quiet);
    }

    // 4. Frame-budget DCVS solver (R2) regressions:
    // 4a. FenceCompleteCounter seqlock (contention + 32-bit wrap), FenceTracker seed/wrap,
    //     no denom=1 fabrication on waits==0, and overflow clamp.
    {
        FenceTracker tr{};
        tr.seed(500u, 2500000u, 40u);
        auto zero = tr.sample(500u, 2500000u, 40u, 120u, true);
        assert(zero.waits == 0u && zero.sumUs == 0u && zero.over8 == 0u && frameAvgUs(zero) == 0u);
        // 32-bit wraparound across UINT32_MAX -> 0
        tr.seed(UINT32_MAX - 1u, UINT32_MAX - 100u, UINT32_MAX);
        auto wrapped = tr.sample(1u, 7899u, 0u, 120u, true);
        assert(wrapped.waits == 3u && wrapped.sumUs == 8000u && wrapped.over8 == 1u);
        assert(frameAvgUs(wrapped) == 8000u / 3u);
        // Zero completions must NEVER fabricate denom=1 even if sumUs were non-zero.
        FrameSample bogus{0u, 9400u, 0u, 120u, true};
        assert(frameAvgUs(bogus) == 0u);
        // Extreme sum clamp prevents uint64/uint32 overflow
        FrameSample huge{1u, UINT32_MAX, 1u, 120u, true};
        assert(frameAvgUs(huge) == kFrameUsClampMax);
        assert(levelForMhz(270u) == 1u && levelForMhz(547u) == 4u &&
               levelForMhz(607u) == 6u && levelForMhz(9999u) == 6u);

        // FenceCompleteCounter seqlock: odd-seq contention (both seed and mid-run) + 32-bit wrap.
        FenceCompleteCounter fc{};
        fc.seq = UINT32_MAX - 1u; // even (0xfffffffe)
        fc.completed = UINT32_MAX;
        fc.sumUs = UINT32_MAX - 1000u;
        fc.over8 = UINT32_MAX;
        // Odd seq simulates active writer: snapshot() must fail cleanly, seed stays uninitialized.
        fc.seq = UINT32_MAX; // odd
        FenceCompleteSnapshot snap{};
        assert(!fc.snapshot(snap));
        FenceTracker tr2{};
        tr2.seed(fc);
        assert(!tr2.initialized);
        // Restore even seq -> first sample seeds baseline without emitting a boot-history spike.
        fc.seq = UINT32_MAX - 1u;
        auto first = tr2.sample(fc, 120u, true);
        assert(tr2.initialized && first.waits == 0u && first.sumUs == 0u && first.over8 == 0u);
        // Record two waits across 32-bit wrap (8500 us >= 8000 + 2500 us < 8000).
        fc.record(8500u);
        fc.record(2500u);
        assert(fc.seq == 2u);
        // Mid-run odd-seq contention leaves prev* untouched and returns empty sample.
        fc.seq = 3u;
        auto torn = tr2.sample(fc, 120u, true);
        assert(torn.waits == 0u && torn.sumUs == 0u && torn.over8 == 0u);
        // Next consistent poll captures the full wrapped delta cleanly.
        fc.seq = 2u;
        auto full = tr2.sample(fc, 120u, true);
        assert(full.waits == 2u && full.sumUs == 11000u && full.over8 == 1u);
        assert(frameAvgUs(full) == 5500u);
    }

    // 4a-2. PR #102 window-boundary regressions via real FenceCompleteCounter + FenceTracker:
    //   (i) Upward bias: Wait 1 (33-37 ms, 4 ms) crosses into poll 2 + Wait 2 (54-58 ms, 4 ms)
    //       in poll 2 -> poll 2 sees 2 completions / 8000 us (avg 4000 us) -> stays L3 (NO false L6!).
    //   (ii) Downward bias: Wait 1 (38-45.4 ms, 7.4 ms) completes in poll 2 while Wait 2 starts
    //        at 71 ms (unfinished at 72 ms) -> poll 2 sees 1 completion / 7400 us -> boosts L6!
    {
        // (i) Upward bias replay (120 Hz, L3, busy=22%, 46 C, 36 ms polls)
        FenceCompleteCounter fc{};
        FenceTracker tr{};
        tr.seed(fc);
        InstantTrace p{};
        uint64_t t = 100000ULL;
        // Poll 1 at t=36 ms: Wait 1 started at 33 ms (not yet complete) -> 0 completions
        auto f1 = tr.sample(fc, 120u, true);
        assert(f1.waits == 0u && f1.sumUs == 0u);
        auto d1 = p.step(3u, t, true, 22u, 255u, 460, true, false, f1);
        assert(d1.level == 3u && !p.frameBoosted);
        // Between poll 1 and poll 2: Wait 1 completes at 37 ms (4000 us) & Wait 2 completes at 58 ms (4000 us)
        fc.record(4000u);
        fc.record(4000u);
        // Poll 2 at t=72 ms: 2 completions, sum=8000 us -> avg=4000 us (< 5600 target) -> stays L3!
        t += 36000ULL;
        auto f2 = tr.sample(fc, 120u, true);
        assert(f2.waits == 2u && f2.sumUs == 8000u && f2.over8 == 0u && frameAvgUs(f2) == 4000u);
        auto d2 = p.step(d1.level, t, true, 22u, 255u, 460, true, false, f2);
        assert(d2.level == 3u && !p.frameBoosted && p.overBudgetUntilUs == 0ULL);
    }
    {
        // (ii) Downward bias replay (120 Hz, L3, busy=22%, 46 C, 36 ms polls)
        FenceCompleteCounter fc{};
        FenceTracker tr{};
        tr.seed(fc);
        InstantTrace p{};
        uint64_t t = 100000ULL;
        // Poll 1 at t=36 ms: idle / 0 completions
        auto f1 = tr.sample(fc, 120u, true);
        auto d1 = p.step(3u, t, true, 22u, 255u, 460, true, false, f1);
        assert(d1.level == 3u);
        // Wait 1 (38-45.4 ms) completes with 7400 us; Wait 2 starts at 71 ms (unfinished at 72 ms -> not recorded).
        fc.record(7400u);
        t += 36000ULL;
        auto f2 = tr.sample(fc, 120u, true);
        assert(f2.waits == 1u && f2.sumUs == 7400u && f2.over8 == 0u && frameAvgUs(f2) == 7400u);
        auto d2 = p.step(d1.level, t, true, 22u, 255u, 460, true, false, f2);
        assert(d2.level == 6u && d2.reason == Demand && p.frameBoosted);
    }

    // 4b. swiftui_settings (#233 reproduction): L3 500 MHz, busy=20%, 40 ms frame spacing
    //     straddling 36 ms polls, 9.41 ms / over8=1 -> climbs to L6 and holds rock-solid without deaf.
    {
        InstantTrace p{};
        unsigned lv = 3u;
        uint64_t t = 100000ULL;
        auto d0 = p.step(lv, t, true, 20u, 255u, 480, true, false, {1u, 9410u, 1u, 120u, true});
        assert(d0.level == 6u && d0.reason == Demand && p.frameBoosted);
        lv = d0.level;
        // 40 consecutive polls (~1.44 s): alternating inter-frame gap (!submitted, 0 waits)
        // and completed 7.35 ms frame at L6 (~20% busy) must NEVER drop below L6 or fire deaf!
        for (unsigned i = 1; i <= 40; ++i) {
            t += 36000ULL;
            const bool frameTick = (i % 2 == 0);
            FrameSample fs = frameTick ? FrameSample{1u, 7350u, 0u, 120u, true}
                                       : FrameSample{0u, 0u, 0u, 120u, true};
            auto d = p.step(lv, t, frameTick, 20u, 255u, 480, true, false, fs);
            assert(d.level == 6u && p.deafUntilUs == 0ULL);
            lv = d.level;
        }
        // True idle (>= kFrameIdleUs without submit) returns cleanly to L1 and clears lastFrameUs.
        auto quiet = p.step(lv, t + kFrameIdleUs, false, 0u, 255u, 480, true, false, {0u, 0u, 0u, 120u, true});
        assert(quiet.level == floorLevel && quiet.reason == Quiet && p.lastFrameUs == 0u);
    }

    // 4c. finder_like (#233 reproduction): L2 410 MHz, busy=22%, 6.87 ms -> climbs to L5/L6,
    //     then predictive step-down hysteresis stabilizes at L5 (606 MHz) with 0 sawtooth!
    {
        InstantTrace p{};
        unsigned lv = 2u;
        uint64_t t = 100000ULL;
        auto d0 = p.step(lv, t, true, 22u, 255u, 470, true, false, {1u, 6870u, 1u, 120u, true});
        assert(d0.level == 6u);
        lv = d0.level;
        // At L6 (640 MHz), 6.87ms * (410/640) = 4.40 ms -> after 320 ms hold expires, steps L6 -> L5
        // where 4.40ms * (640/606) = 4.65 ms (which at L4=547 MHz would be 5.15 ms > 4.80 ms downUs).
        unsigned changes = 0u;
        for (unsigned i = 1; i <= 50; ++i) {
            t += 36000ULL;
            const uint32_t fUs = (lv == 6u) ? 4400u : 4650u;
            auto d = p.step(lv, t, true, 22u, 255u, 470, true, false, {1u, fUs, 0u, 120u, true});
            if (d.level != lv) ++changes;
            lv = d.level;
        }
        assert(lv == 5u && changes == 1u); // single clean 6 -> 5 step, ZERO 5<->4<->3 sawtooth!
    }

    // 4d. glass control (#233): light 120 Hz frames (2.58 ms, over8=0, busy=15%) step down cleanly!
    {
        InstantTrace p{};
        unsigned lv = 6u;
        uint64_t t = 100000ULL;
        for (unsigned i = 1; i <= 25; ++i) {
            t += 36000ULL;
            auto d = p.step(lv, t, true, 15u, 255u, 470, true, false, {2u, 5160u, 0u, 120u, true});
            lv = d.level;
        }
        assert(lv == 2u); // stepped 6 -> 5 -> 4 -> 3 -> 2 without over-boosting
    }

    // 4e. Idle blinking cursor (500 ms > kFrameIdleUs, busy=3%, 400 us frame, input=false):
    //     must NEVER bounce to L4 (547 MHz); wakes only to L2 and settles cleanly to L1.
    {
        InstantTrace p{};
        unsigned lv = floorLevel;
        uint64_t t = 100000ULL;
        for (unsigned blink = 0; blink < 10; ++blink) {
            t += 500000ULL;
            auto q = p.step(lv, t - 50000ULL, false, 0u, 255u, 460, true, false, {0u, 0u, 0u, 120u, true});
            assert(q.level == floorLevel && q.reason == Quiet);
            auto w = p.step(q.level, t, true, 3u, 255u, 460, true, false, {1u, 400u, 0u, 120u, true});
            assert(w.level == 2u && !p.frameBoosted);
            lv = w.level;
        }
    }

    // 4f. Human drag inputHold (380 ms L4 floor) + clean release back to L1.
    {
        InstantTrace p{};
        uint64_t t = 100000ULL;
        auto d0 = p.step(floorLevel, t, true, 10u, 255u, 460, true, true, {0u, 0u, 0u, 120u, true});
        assert(d0.level == kInteractiveFloorLv && p.frameBoosted);
        unsigned lv = d0.level;
        // Hold L4 through light submits within 380 ms window
        for (unsigned i = 1; i <= 9; ++i) {
            t += 36000ULL;
            auto d = p.step(lv, t, true, 10u, 255u, 460, true, false, {1u, 1500u, 0u, 120u, true});
            assert(d.level == kInteractiveFloorLv);
            lv = d.level;
        }
        // After 380 ms expires with light 1.5 ms frames & 10% busy -> decays 4 -> 3 -> 2 -> 1
        for (unsigned i = 1; i <= 20; ++i) {
            t += 36000ULL;
            auto d = p.step(lv, t, true, 10u, 255u, 460, true, false, {1u, 1500u, 0u, 120u, true});
            lv = d.level;
        }
        assert(lv == floorLevel);
    }

    // 4g. 60 Hz mode: 8.5 ms frame with over8=1 MUST NOT trigger 120 Hz boost,
    //     while 11.5 ms boosts L5 and 15.0 ms boosts L6.
    {
        InstantTrace p{};
        uint64_t t = 100000ULL;
        auto ok60 = p.step(2u, t, true, 15u, 255u, 460, true, false, {1u, 8500u, 1u, 60u, true});
        assert(ok60.level == 2u && !p.frameBoosted);
        auto heavy60 = p.step(2u, t + 36000ULL, true, 15u, 255u, 460, true, false, {1u, 11500u, 1u, 60u, true});
        assert(heavy60.level == 5u && p.frameBoosted);
        auto miss60 = p.step(5u, t + 72000ULL, true, 15u, 255u, 460, true, false, {1u, 15000u, 1u, 60u, true});
        assert(miss60.level == 6u && p.frameBoosted);
    }

    // 4h. Non-GPU-bound stall deaf backoff (8 polls at L6 with busy=5% & 18 ms wait -> 1 s backoff).
    {
        InstantTrace p{};
        unsigned lv = 6u;
        uint64_t t = 100000ULL;
        for (unsigned i = 1; i <= 7; ++i) {
            t += 36000ULL;
            auto d = p.step(lv, t, true, 5u, 255u, 470, true, false, {1u, 18000u, 1u, 120u, true});
            assert(d.level == 6u && p.deafUntilUs == 0ULL);
            lv = d.level;
        }
        // 8th stalled poll arms 1.0 s deaf backoff and releases overBudget hold
        t += 36000ULL;
        auto trig = p.step(lv, t, true, 5u, 255u, 470, true, false, {1u, 18000u, 1u, 120u, true});
        assert(p.deafUntilUs == t + kDeafBackoffUs);
        lv = trig.level;
        // During deaf window, GPU steps down cleanly via busyPct=5% instead of pinning L6!
        for (unsigned i = 1; i <= 15; ++i) {
            t += 36000ULL;
            auto d = p.step(lv, t, true, 5u, 255u, 470, true, false, {1u, 18000u, 1u, 120u, true});
            lv = d.level;
        }
        assert(lv < 6u && lv <= 2u);
        // After 1.0 s deaf backoff expires, real GPU work can boost again cleanly.
        t += kDeafBackoffUs;
        auto rearmed = p.step(lv, t, true, 25u, 255u, 470, true, false, {1u, 9000u, 1u, 120u, true});
        assert(rearmed.level == 6u);
    }

    // 4h-2. PR #102 non-consecutive deafStreak regression: alternating 18 ms slow waits with
    //       healthy no-wait polls (haveFrame=false, busy=90%) at L6 for 20 rounds must reset
    //       deafStreak on every no-wait poll and NEVER trip the 1.0 s deaf backoff!
    {
        InstantTrace p{};
        unsigned lv = 6u;
        uint64_t t = 100000ULL;
        for (unsigned round = 0; round < 20; ++round) {
            t += 36000ULL;
            auto slow = p.step(lv, t, true, 5u, 255u, 470, true, false, {1u, 18000u, 1u, 120u, true});
            assert(slow.level == 6u && p.deafStreak == 1u && p.deafUntilUs == 0ULL);
            lv = slow.level;
            t += 36000ULL;
            auto healthy = p.step(lv, t, true, 90u, 255u, 470, true, false, {0u, 0u, 0u, 120u, true});
            assert(healthy.level == 6u && p.deafStreak == 0u && p.deafUntilUs == 0ULL);
            lv = healthy.level;
        }
    }

    // L3 is a stall ceiling only while LPM or a thermal limit makes it one.
    // Keep a fresh submit throughout so Quiet cannot clear the backoff early.
    {
        Policy p{};
        uint64_t t = 100000;
        unsigned lv = kLowPowerMaxLevel;
        auto poll = [&](bool lpm, unsigned busy, uint32_t wait, uint64_t dt = 36000) {
            t += dt;
            const FrameSample frame{1, wait, 1, 120, true};
            auto d = p.step(lv,t,{t,0},busy,255,450,true,Trend::Normal,frame,
                            lpm ? kLowPowerMaxLevel : kMaxLevel);
            lv = clampDecisionForLowPower(d,lpm).level;
            return lv;
        };
        for (unsigned i = 1; i <= 7; ++i) {
            assert(poll(true,14,12000) == 3 && p.deafStreak == i);
            assert(!p.deafUntilUs);
        }
        assert(poll(false,14,12000) == 6 && !p.deafStreak && !p.deafUntilUs);
        assert(poll(true,15,12000) == 3 && !p.deafStreak);
        assert(poll(true,14,12000) == 3 && p.deafStreak == 1);
        assert(poll(true,14,11999) == 3 && !p.deafStreak);
        assert(poll(true,14,12000) == 3 && p.deafStreak == 1);
        assert(poll(true,15,12000) == 3 && !p.deafStreak);
        for (unsigned i = 1; i <= 7; ++i)
            assert(poll(true,5,18000) == 3 && p.deafStreak == i && !p.deafUntilUs);
        assert(poll(true,5,18000) == 3 && p.deafUntilUs == t + 1000000);
        assert(!p.overBudgetUntilUs && p.holdFloor == floorLevel);
        const auto deadline = p.deafUntilUs;
        for (unsigned i = 0; i < 27; ++i) assert(poll(false,5,18000) <= 3);
        assert(poll(false,5,18000,deadline - t - 1) == floorLevel && t == deadline - 1);
        assert(poll(false,5,18000,1) == 6 && t == deadline);
    }

    // 4i. Thermal wall ABSOLUTE priority over frame-budget + inputHold!
    {
        InstantTrace p{};
        const FrameSample hotFrame{1u, 15000u, 1u, 120u, true};
        auto w1 = p.step(2u, 100000ULL, true, 30u, 255u, warm, true, true, hotFrame);
        assert(w1.level == 4u && w1.reason == Warm);
        auto w2 = p.step(4u, 136000ULL, true, 30u, 255u, warmMid, true, true, hotFrame);
        assert(w2.level == 3u && w2.reason == Warm);
        auto w2Hold = p.step(3u, 172000ULL, true, 30u, 255u, warmMid, true, true, hotFrame);
        assert(w2Hold.level == 3u && !p.frameBoosted);
        auto w3 = p.step(3u, 208000ULL, true, 30u, 255u, hot, true, true, hotFrame);
        assert(w3.level == floorLevel && w3.reason == Cooling);
    }

    // 4j. Completion on !submitted poll from settledLow at L1 + gk-dcvs-frame=0 rollback + edge guards.
    {
        InstantTrace p{};
        p.lastDemand = 100000ULL;
        p.settledLow = true;
        auto midDone = p.step(floorLevel, 136000ULL, false, 10u, 255u, 460, true, false, {1u, 9000u, 1u, 120u, true});
        assert(midDone.level == 6u && midDone.reason == Demand && !p.settledLow && p.frameBoosted);
        // Rollback (frame.enabled == false): heavy frame ignored, identical to legacy busy-only policy.
        InstantTrace off{};
        auto r = off.step(2u, 100000ULL, true, 20u, 255u, 460, true, false, {1u, 12000u, 1u, 120u, false});
        assert(r.level == 2u && !off.frameBoosted && off.lastFrameUs == 0u);
        // Out-of-range level and UINT64_MAX timestamp saturation safety.
        InstantTrace sat{};
        auto s1 = sat.step(0u, UINT64_MAX - 10ULL, true, 20u, 255u, 460, true, true, {1u, 9000u, 1u, 120u, true});
        assert(s1.level == 6u && sat.overBudgetUntilUs == UINT64_MAX && sat.inputHoldUntilUs == UINT64_MAX);
        auto s2 = sat.step(99u, UINT64_MAX, true, 20u, 255u, 460, true, false, {1u, 9000u, 1u, 120u, true});
        assert(s2.level == 6u);
    }

    // 5. Low Power Mode soft ceiling (kLowPowerMaxLevel = L3 = 500 MHz):
    //    - Heavy load clamped to L3 when LPM ON; immediate L6 -> L3 drop even on Hold;
    //    - LPM OFF immediately restores full L5/L6 climb;
    //    - Stricter thermal walls (WarmMid 62.5 C -> L3, Cooling 65.0 C -> L1), Quiet, and Invalid
    //      are strictly preserved (LPM never raises floorLevel);
    //    - Defensive cap bounds prevent Level 0 or >6;
    //    - Frame-budget + interactive boosts are strictly capped to L3 under LPM ON
    //      and restore L6 immediately when LPM turns OFF.
    {
        static_assert(kLowPowerMaxLevel == 3u, "LPM GPU ceiling must be L3 (500 MHz SVS_L1)");
        InstantTrace lpm{};
        uint64_t t = 50000ULL;
        // Heavy load with LPM ON clamps promotion to L3 (500 MHz).
        auto d1 = clampDecisionForLowPower(lpm.step(floorLevel, t, true, 90, 255, 450, true), true);
        assert(d1.level == kLowPowerMaxLevel);
        t += 36000ULL;
        auto d2 = clampDecisionForLowPower(lpm.step(d1.level, t, true, 95, 255, 450, true), true);
        assert(d2.level == kLowPowerMaxLevel);
        // LPM OFF immediately releases L3 -> L5 -> L6 under sustained load.
        t += 36000ULL;
        auto d3 = clampDecisionForLowPower(lpm.step(d2.level, t, true, 95, 255, 450, true), false);
        assert(d3.level == 5u);
        t += 36000ULL;
        auto d4 = clampDecisionForLowPower(lpm.step(d3.level, t, true, 95, 255, 450, true), false);
        assert(d4.level == 6u);
        // Toggling LPM ON while busy at L6 (even on Hold without a new submit) clamps 6 -> 3 immediately.
        t += 36000ULL;
        auto dHold = clampDecisionForLowPower(lpm.step(6u, t, false, 95, 255, 450, true), true);
        assert(dHold.level == kLowPowerMaxLevel && dHold.reason == Hold);
        // Thermal caps remain strictly authoritative under LPM:
        // Warm (60.0 C) -> L3 (tighter than L4); WarmMid (62.5 C) -> L3 Warm; Hot (65.0 C) -> L1 Cooling.
        t += 36000ULL;
        auto dWarm = clampDecisionForLowPower(lpm.step(4u, t, true, 95, 255, warm, true), true);
        assert(dWarm.level == kLowPowerMaxLevel);
        t += 36000ULL;
        auto dMid = clampDecisionForLowPower(lpm.step(3u, t, true, 95, 255, warmMid, true), true);
        assert(dMid.level == 3u && dMid.reason == Warm);
        t += 36000ULL;
        auto dHot = clampDecisionForLowPower(lpm.step(3u, t, true, 95, 255, hot, true), true);
        assert(dHot.level == floorLevel && dHot.reason == Cooling);
        // Invalid & Quiet remain at floorLevel (1), never raised.
        assert(clampDecisionForLowPower({floorLevel, Invalid}, true).level == floorLevel);
        assert(clampDecisionForLowPower({floorLevel, Quiet}, true).level == floorLevel);
        assert(clampDecisionForLowPower({2u, Load}, true).level == 2u);
        // Defensive bounds: cap=0 never emits Level 0 (off); cap>6 stays <=6.
        assert(clampDecisionForLowPower({6u, Load}, true, 0u).level == floorLevel);
        assert(clampDecisionForLowPower({6u, Load}, true, 99u).level == 6u);

        // Frame-budget (9 ms 120 Hz over-budget + interactive drag) vs LPM:
        // LPM ON caps boost strictly to L3; LPM OFF immediately restores L6; Cooling/Quiet still L1.
        InstantTrace fbLpm{};
        uint64_t ft = 100000ULL;
        const FrameSample over9{1u, 9000u, 1u, 120u, true};
        auto capped = clampDecisionForLowPower(
            fbLpm.step(2u, ft, true, 20u, 255u, 460, true, true, over9), true);
        assert(capped.level == kLowPowerMaxLevel);
        ft += 36000ULL;
        auto restored = clampDecisionForLowPower(
            fbLpm.step(capped.level, ft, true, 20u, 255u, 460, true, false, over9), false);
        assert(restored.level == 6u && restored.reason == Demand);
        ft += 36000ULL;
        auto cooled = clampDecisionForLowPower(
            fbLpm.step(restored.level, ft, true, 20u, 255u, hot, true, true, over9), true);
        assert(cooled.level == floorLevel && cooled.reason == Cooling);
        auto quieted = clampDecisionForLowPower(
            fbLpm.step(3u, ft + idleUs, false, 0u, 255u, 460, true, false, {0u, 0u, 0u, 120u, true}), true);
        assert(quieted.level == floorLevel && quieted.reason == Quiet);
    }

    // A longer frame-mode hold must not replay stale notifications, keep an
    // old drag past its deadline, or revive a boost across an unobserved gap.
    {
        static_assert(idleUs == 120000 && kFrameIdleUs == 350000);
        const FrameSample empty{0, 0, 0, 120, true};
        const FrameSample late{1, 9000, 1, 120, true};
        Policy p{};
        auto poll = [&](unsigned lv, uint64_t at, Activity event, const FrameSample &f) {
            return p.step(lv,at,event,5,255,410,true,Trend::Normal,f);
        };
        assert(poll(1,220000,{100000,100000},late).reason == Quiet);
        assert(!p.inputHoldUntilUs && !p.overBudgetUntilUs);
        assert(poll(1,230000,{0,130000},empty).level == kInteractiveFloorLv);
        assert(p.inputHoldUntilUs == 130000 + kInputFloorHoldUs);
        assert(poll(4,479999,{},empty).level == 4);
        auto gap = p;
        assert(poll(4,480000,{},late).reason == Quiet);
        assert(!p.inputHoldUntilUs && !p.overBudgetUntilUs && !p.frameBoosted);
        auto cold = gap.step(4,480000,{480000,0},5,255,410,true,Trend::Normal,empty);
        assert(cold.level == 2 && cold.reason == Demand && !gap.inputHoldUntilUs);
    }
    // Missed frames and input cannot release a retained cap or rearm a
    // missing sensor. Clamp after the solver, including completion-only polls.
    {
        Policy p{};
        const FrameSample late{1, 15000, 1, 120, true};
        uint64_t t = 0;
        unsigned lv = 6;
        auto poll = [&](int peak, unsigned mask, bool input, bool lpm) {
            t += 36000;
            auto d = p.step(lv,t,{0,input ? t : 0},95,mask,peak,true,Trend::Normal,late);
            d = clampDecisionForLowPower(d,lpm);
            lv = d.level;
            return d;
        };
        assert(poll(warmMid,255,true,false).level == 3);
        assert(poll(warmMid-1,255,false,false).level == 3);
        assert(poll(warmMid-1,255,true,false).level == 3);
        assert(poll(warmMid-1,255,true,false).level == 4);
        assert(poll(cool,255,false,true).level == kLowPowerMaxLevel);
        assert(poll(cool,254,true,false).reason == Invalid && lv == floorLevel);
        assert(!p.inputHoldUntilUs && !p.overBudgetUntilUs && !p.lastFrameUs);
        assert(poll(cool,255,true,false).reason == Cooling && lv == floorLevel);
        assert(poll(cool+1,255,true,false).reason == Cooling && lv == floorLevel);
        assert(poll(cool,255,true,false).reason == Cooling && lv == floorLevel);
        assert(poll(cool,255,true,false).reason == Cooling && lv == floorLevel);
        assert(poll(cool,255,true,false).level == 6);
        assert(poll(hot,255,true,true).reason == Cooling && lv == floorLevel);
    }

    std::puts("PASS A690 DCVS counters, switch retirement, thermal limits, frame-budget solver and LPM cap");
}
