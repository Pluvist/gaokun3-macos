// SPDX-License-Identifier: BSD-2-Clause-Patent
// Included by the hosted ecogpu fixture. Keep the production wait, counter
// validation, frame solver, LPM clamp, voting and statistics code in the loop.
static struct PerfRun {
    perfstats::Tracker tracker{};
    perfstats::Snapshot snapshot{};
    bool observe, expired, resumed;
    unsigned cut, nextFrame, early, rates, lastRead, lastPublish, peaks, mixed, zeros, light, probeAt;
    uint64_t lastBusy, publishedBusy;
} perf;

// Use the XO endpoints: a sub-tick remainder can cross a later boundary.
static uint64_t xoSince(unsigned start) {
    return uint64_t(sim.now) * 192 / 10 - uint64_t(start) * 192 / 10;
}

void gaokun::publishPerfStats(perfstats::Utilization u, unsigned recoveries, uint64_t us, bool force) {
    if (!perf.observe) return;
    assert(!force && us == clockUs() && !recoveries);
    const unsigned dt = sim.now - perf.lastRead;
    const bool gap = dt >= perfstats::kInvalidExpireUs;
    const bool backwards = sim.busyTicks < perf.lastBusy;
    if (gap || backwards) {
        assert(!u.count && !u.sum);
        // A backwards short tail can still have a valid older policy anchor.
        assert(gap ? dcvs::st.busy == 101 : dcvs::st.busy <= 100);
    } else {
        assert(u.count == xoSince(perf.lastRead));
        assert(u.sum == (sim.busyTicks - perf.lastBusy) * 100);
        if (dt == 2000) assert(!u.sum && dcvs::st.busy > 50);
    }
    if (dt == 499999 || dt == 500000)
        assert(perf.tracker.windowSum && u.count && !u.sum);
    perf.lastRead = sim.now;
    perf.lastBusy = sim.busyTicks;
    auto &out = perf.snapshot;
    const bool due = perf.tracker.observe(u, us, 0, 0, recoveries, out);
    const bool expire = gap || (backwards && perf.early == 3);
    assert(due == (expire || !perf.lastPublish ||
                   sim.now - perf.lastPublish >= perfstats::kPublishIntervalUs));
    if (!due) return;
    if (expire) {
        assert(!out.utilValid && !out.deviceUtilPct);
        assert(!perf.tracker.windowCount && !perf.tracker.windowSum);
        perf.expired = true;
    } else if (dt == 500000) {
        // A full valid idle window must drop the unpublished pre-gap peak.
        assert(out.utilValid && out.deviceUtilPct == 0);
        ++perf.zeros;
    } else {
        // Oracle uses the two publication endpoints, independent of the
        // number of worker polls, overlapping anchors and frame periods.
        const auto elapsed = xoSince(perf.lastPublish);
        const auto active = sim.busyTicks - perf.publishedBusy;
        assert(active <= elapsed);
        if (dt == 499999) assert(out.utilValid && out.deviceUtilPct > 0 && active > 0);
        const auto rounded = (active * 100 + elapsed / 2) / elapsed;
        assert(out.utilValid && out.deviceUtilPct == (active && !rounded ? 1 : rounded));
        if (!perf.cut) {
            assert(out.deviceUtilPct == 100);
            ++perf.peaks;
        } else if (perf.resumed) {
            assert(out.deviceUtilPct > 0 && out.deviceUtilPct <= 10);
            ++perf.light;
        } else if (perf.lastPublish < perf.cut || perf.lastPublish < perf.probeAt) {
            assert(out.deviceUtilPct > 0 && out.deviceUtilPct < 100);
            ++perf.mixed;
        } else {
            assert(!out.deviceUtilPct);
            ++perf.zeros;
        }
    }
    perf.lastPublish = sim.now;
    perf.publishedBusy = sim.busyTicks;
}

// A successful mock HFI exchange changes st.current once. Compare every
// decision and acknowledged vote at its original timestamp with a no-op sink.
static unsigned decisions[256][9];
static int perfWait() {
    const auto &s = dcvs::st;
    const unsigned row[] = {sim.now, s.current, s.reason, s.busy, s.changes,
                            s.wakes, s.demand, s.lastFrameUs, s.bad};
    static_assert(sizeof(row) == sizeof(decisions[0]));
    assert(sim.waits < sizeof(decisions) / sizeof(decisions[0]) && sim.attempts == s.changes);
    auto &expected = decisions[sim.waits++];
    if (perf.observe) assert(!__builtin_memcmp(expected, row, sizeof(row)));
    else __builtin_memcpy(expected, row, sizeof(row));
    if (s.lowPower) assert(s.current <= dcvs::kLowPowerMaxLevel);
    if (!perf.cut && s.polls) perf.rates |= panelHz == 60 ? 1u : 2u;
    if (!perf.cut && sim.now >= 1100000) {
        // At the 50 ms M9 anchor the first poll lands on 60 Hz. Busy
        // alone can reach L6 before a frame boost is needed.
        assert(perf.rates == 3 && s.current == 6 && s.busy == 100 && s.lastFrameUs == 8000);
        if (!panel.orderedScan) assert(s.frameBoosts);
        perf.cut = sim.now;
        sim.cyclesLeft = 0;
        perf.nextFrame = perf.cut + 1700000;
    }
    sim.woke = false;
    if (perf.cut) {
        const auto idle = sim.now - perf.cut;
        if (idle >= 2900000) {
            dcvs::put(dcvs::st.stop, 1);
            return 0;
        }
        if (trace.pattern == PerfBoundary || trace.pattern == PerfBeforeBoundary) {
            const unsigned pause = trace.pattern == PerfBoundary ? 500000 : 499999;
            if (idle == 4000) {
                advance(sim.now + pause);
                return 0;
            }
            if (idle == 4000 + pause) {
                assert(s.current == 1 && s.reason == dcvs::Quiet && !s.busy && !s.lastFrameUs);
                // One busy floor poll with no submit cannot create demand.
                perf.probeAt = sim.now + sim.delay;
                sim.cyclesLeft = uint64_t(sim.delay) * dcvs::kLevelMhz[1];
                advance(perf.probeAt);
                return 0;
            }
            if (perf.probeAt && sim.now == perf.probeAt) {
                assert(s.current == 1 && s.reason == dcvs::Quiet && s.busy == 100);
                advance(sim.now + 2000);
                gaokun_dcvs_notify_submit();
                assert(sim.woke);
                return THREAD_AWAKENED;
            }
            if (perf.probeAt && sim.now == perf.probeAt + 2000) {
                // No frame hold or input. Using the 0% stats tail in
                // Policy::step instead of the 92/96% anchor would vote L2.
                assert(s.busy == (panel.orderedScan ? 96u : 92u) && !s.lastFrameUs);
                assert(s.current == 5 && s.reason == dcvs::Demand);
            }
        }
        if (idle >= 400000 && !perf.resumed &&
            (!perf.probeAt || sim.now >= perf.probeAt + 2000 + 400000)) {
            assert(s.current == 1 && !s.lastFrameUs);
            if (trace.pattern == PerfStall && idle == 4000 + perfstats::kInvalidExpireUs)
                assert(s.busy == 101 && s.reason == dcvs::Invalid && s.bad == 1);
            else assert(!s.busy);
        }
        if (perf.early < (trace.pattern == PerfRollback ? 3u : 2u)) {
            advance(sim.now + 2000);
            if (trace.pattern == PerfRollback) --sim.busyTicks;
            gaokun_dcvs_set_low_power(++perf.early % 2 != 0);
            assert(sim.woke);
            return THREAD_AWAKENED;
        }
        if (trace.pattern == PerfStall && idle == 4000) {
            advance(sim.now + perfstats::kInvalidExpireUs);
            return 0;
        }
    }
    const unsigned end = sim.now + sim.delay;
    while ((!perf.cut || trace.pattern == PerfIdle) && perf.nextFrame <= end) {
        advance(perf.nextFrame);
        if (sim.frames && (!perf.cut || perf.resumed))
            gaokun_dcvs_observe_fence_complete(perf.cut ? 1000 : 8000);
        perf.resumed = perf.cut != 0;
        panelHz = (++sim.frames % 2) ? 60 : 120;
        perf.nextFrame += panelHz == 60 ? 16667 : 8333;
        // Saturated until cut, then a 1 ms job per frame after the pause.
        sim.cyclesLeft = perf.cut ? dcvs::kLevelMhz[s.current] * 1000u : 1ULL << 40;
        gaokun_dcvs_notify_submit();
        if (sim.woke) return THREAD_AWAKENED;
    }
    advance(end);
    return 0;
}

static void drive(bool cp, Trace work);
static void performanceReplay() {
    frameBudget = true;
    const Pattern modes[] = {PerfIdle, PerfStall, PerfRollback, PerfBeforeBoundary, PerfBoundary};
    for (unsigned cp = 0; cp <= 1; ++cp) for (auto mode : modes) {
        unsigned waits = 0;
        for (unsigned observe = 0; observe <= 1; ++observe) {
            perf = {};
            perf.observe = observe;
            panelHz = 120;
            if (observe) assert(perf.tracker.observe({}, 0, 0, 0, 0, perf.snapshot, true));
            drive(cp, {0, 0, 0, false, 410, 0, mode});
            if (!observe) waits = sim.waits;
        }
        assert(waits == sim.waits && perf.peaks >= 2 && perf.zeros >= 2);
        assert(perf.expired == (mode == PerfStall || mode == PerfRollback));
        if (mode == PerfBoundary || mode == PerfBeforeBoundary) {
            assert(perf.probeAt && !perf.light && dcvs::st.wakes == 3);
            assert(perf.mixed == (mode == PerfBoundary ? 1u : 2u));
        } else {
            assert(mode == PerfIdle ? perf.mixed == 1 && perf.light >= 2 : !perf.mixed && !perf.light);
        }
        printf("%s stats mode=%u waits=%u earlyLpm=%u peak/mixed/zero/light=%u/%u/%u/%u expired=%u\n",
               cp ? "M9" : "GMU", unsigned(mode - PerfIdle), waits, perf.early,
               perf.peaks, perf.mixed, perf.zeros, perf.light, unsigned(perf.expired));
    }
    perf = {};
    panelHz = 120;
    frameBudget = false;
}
