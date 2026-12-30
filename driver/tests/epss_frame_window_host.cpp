// SPDX-License-Identifier: BSD-2-Clause-Patent
// Full worker and governor with mock time, waits, hardware and swap validation.
#include <kern/clock.h>
#include "GaokunEpssPolicy.h"
#define main fixtureMain
#define gaokun_dcvs_take_thermal_state fixtureThermal
#define assert_wait_timeout fixtureWait
#define thread_block fixtureBlock
#define IOSleep fixtureSleep
#include "perf_fixture.inc"
#undef gaokun_dcvs_take_thermal_state
#undef IOSleep
#undef thread_block
#undef assert_wait_timeout
#undef main

extern "C" void seedCount(uint64_t);
extern "C" uint64_t publishedCount();
extern "C" int gaokun_cpu8_online() { return 1; }
extern "C" void gaokun_dcvs_notify_input() {}
void mock_perf_published() {}

static const char *name;
static bool is(const char *s) { return !strcmp(name, s); }
static constexpr uint64_t ms = 1000000;
static uint64_t seed, boot, firstMs, deadline, normal;
static unsigned delayMs, count, polls, cost, firstGear, hold, renew, extension, delta;
static bool started, clockHook, panelHook, observedOff, armHook, waited;
static const char *tail;
static unsigned gear() { return gEpssRegs[0x2320 / 4]; }
static void advance(uint64_t ns) {
    gNowNs += ns;
    gCpuIdle += unsigned(ns / 1000);
    for (auto &idle : gIdle) idle += ns * 24 / 1000;
}
static void publish(uint64_t end, unsigned us) {
    const auto start = end - us * 1000ULL;
    gaokun_frame_timing(start, start + 500000, end);
    assert(publishedCount() == seed + ++count);
}
static void frame(unsigned us = 1000, unsigned gapMs = 8) {
    advance(gapMs * ms);
    publish(gNowNs, us);
}
static void shortFrame() {
    // 900 ns is a valid publication but rounds down to zero policy us.
    advance(8 * ms);
    gaokun_frame_timing(gNowNs - 900, gNowNs - 400, gNowNs);
    assert(publishedCount() == seed + ++count);
}
static void cycle() {
    gaokun_perf_set_panel_off(true);
    advance(ms);
    gaokun_perf_set_panel_off(false);
}
// LegacyDisplayProbe counts validation before the serial copy reports timing.
// A paused EPSS worker holds neither the display gate nor the backlight loop.
static bool interleaving() { return !strncmp(name, "race-", 5); }
static bool wrapRace() { return is("race-edge") || is("race-expired"); }
static bool delayedPeak() { return wrapRace() || is("race-late"); }
static bool injected;
static void present(unsigned us = 1000) {
    native_legacy_swap_accepted_count = native_legacy_swap_accepted_count + 1;
    frame(us, us >= 8000 ? 16 : 8);
}
extern "C" void afterRead(const char *point) {
    if (!started || injected || !is(point)) return;
    injected = true;
    if (delayedPeak()) {
        if (wrapRace())
            assert(publishedCount() == UINT64_MAX && native_legacy_swap_accepted_count == UINT32_MAX);
        cycle();
        present(15000);
        if (wrapRace()) assert(!publishedCount() && !native_legacy_swap_accepted_count);
        const auto peak = gNowNs;
        present();
        // At 85 ms a 20 ms sleep expires only the peak, not its light tail.
        // Also bracket the exact expiry when both counters wrap.
        const auto age = is("race-late") ? 85 * ms : 100 * ms - (is("race-edge") ? 1000 : 0);
        advance(age - (gNowNs - peak));
        return;
    }
    if (is("race-window") || is("race-base")) {
        present();
        present();
    }
    if (!is("race-same")) cycle();
    if (is("race-frame") || is("race-swaps")) present(15000);
    present();
}
extern "C" void afterClock() {
    if (!clockHook) return;
    clockHook = false;
    frame(15000, 16);
    frame(6000);
    frame();
}
extern "C" unsigned gaokun_dcvs_take_thermal_state(unsigned *level, unsigned *temp) {
    if (panelHook) {
        panelHook = false;
        cycle(); // producer and worker frame read both preceded this transition
    }
    return fixtureThermal(level, temp);
}
extern "C" void observe(const gkepss::Sample &s, const gkepss::Governor &gov) {
    if (!started) return;
    if (interleaving()) {
        assert(injected && !s.panelOff);
        // A heavy frame can bypass the wait entirely. Observe the applied
        // vote here, before this poll writes its own decision.
        if (polls) printf(" gear%u=%u", polls, gear());
        if (polls == 2) {
            assert(!s.lastFrameCostUs && s.recoveredTail == gkepss::FrameTail::None);
            printf(" replay=%u renew=%u waited=%u\n", s.frameDelta,
                   unsigned(gov.boostUntilMs != deadline || gov.normalUntilMs != normal),
                   unsigned(waited));
            throw StopWorker{};
        }
        ++polls;
        printf(" delta%u=%u cost%u=%u sub%u=%u hold%u=%u", polls, s.frameDelta,
               polls, s.lastFrameCostUs, polls, unsigned(s.recoveredTail == gkepss::FrameTail::SubTarget),
               polls, unsigned(gov.boostUntilMs > s.nowMs ? gov.boostUntilMs - s.nowMs : 0));
        deadline = gov.boostUntilMs;
        normal = gov.normalUntilMs;
        return;
    }
    if (armHook) {
        armHook = false;
        frame(15000, 16);
        frame();
        cycle();
        if (is("prearm-fresh")) { frame(15000, 16); frame(); }
        return;
    }
    if (s.panelOff) {
        assert(is("observed") && !observedOff && gov.boostUntilMs == s.nowMs);
        observedOff = true;
        return;
    }
    if (!polls++) {
        assert(!clockHook && !panelHook && (!is("observed") || observedOff));
        firstMs = s.nowMs;
        deadline = gov.boostUntilMs;
        normal = gov.normalUntilMs;
        hold = deadline > firstMs ? unsigned(deadline - firstMs) : 0;
        cost = s.lastFrameCostUs;
        delta = s.frameDelta;
        tail = s.recoveredTail == gkepss::FrameTail::Target ? "target" :
               s.recoveredTail == gkepss::FrameTail::SubTarget ? "sub" : "none";
        assert(count && (s.frameDelta || !cost));
        return;
    }
    // Pairs of fresh light frames repeatedly reuse both publication slots.
    if (gov.boostUntilMs > deadline) extension = unsigned(gov.boostUntilMs - deadline);
    if (gov.boostUntilMs != deadline || gov.normalUntilMs != normal ||
        s.lastFrameCostUs != 1000 || s.recoveredTail != gkepss::FrameTail::None) ++renew;
}

static void schedule() {
    if (delayedPeak()) {
        cycle();
        present(14500); // Distinguish the discarded old peak from the new one.
        return;
    }
    if (interleaving()) {
        if (is("race-base") || is("race-rebase")) cycle();
        if (is("race-rebase") || is("race-frame") || is("race-same")) present(15000);
        if (is("race-same")) present();
        return;
    }
    if (is("prearm") || is("prearm-fresh")) { armHook = true; advance(50 * ms); return; }
    if (is("unblank-zero") || is("unblank-max")) {
        frame(15000, 16);
        // Also wrap the independent legacy counter between the unblank
        // snapshot and the worker. It must not cancel the new measured pair.
        native_legacy_swap_accepted_count = UINT32_MAX;
        cycle();
        assert(gNowNs == (is("unblank-zero") ? 0 : UINT64_MAX));
        native_legacy_swap_accepted_count = 0;
        // The new frame starts exactly on the transition tick.
        frame(15000, 15);
        if (is("unblank-zero")) assert(!publishedCount());
        frame();
        if (is("unblank-max")) assert(!publishedCount());
        return;
    }
    if (is("short-after-cycle") || is("short-three")) {
        frame();
        frame();
        cycle();
        shortFrame();
        if (is("short-three")) { shortFrame(); shortFrame(); }
        return;
    }
    if (is("legacy-old") || is("legacy-fresh") || is("legacy-mixed")) {
        frame();
        gaokun_perf_set_panel_off(true);
        native_legacy_swap_accepted_count = 3;
        advance(ms);
        gaokun_perf_set_panel_off(false);
        if (is("legacy-fresh")) native_legacy_swap_accepted_count = 6;
        if (is("legacy-mixed")) { native_legacy_swap_accepted_count = 4; shortFrame(); }
        return;
    }
    if (is("clock-before")) { clockHook = true; advance(50 * ms); return; }
    if (is("after-zero")) { frame(); frame(); assert(!publishedCount()); frame(7200); frame(); return; }
    if (is("off-last") || is("off-middle") || is("observed")) {
        frame();
        gaokun_perf_set_panel_off(true);
        frame(15000, 16);
        if (is("observed")) return;
        advance(ms);
        gaokun_perf_set_panel_off(false);
        if (is("off-middle")) frame();
        return;
    }
    if (is("late-old") || is("in-flight")) {
        frame();
        advance(16 * ms);
        const auto old = gNowNs;
        cycle();
        advance(2 * ms);
        publish(is("late-old") ? old : gNowNs, 15000);
        if (is("late-old")) frame();
        return;
    }
    frame(15000, 16);
    const auto peak = gNowNs;
    if (is("cycle-only")) { cycle(); return; }
    if (is("cadence")) { cycle(); frame(7200); return; }
    if (is("wrap-target")) { frame(6000); assert(!publishedCount()); return; }
    if (is("repeat-on")) gaokun_perf_set_panel_off(false);
    if (is("wrap-peak")) assert(!publishedCount());
    if (is("after-read")) panelHook = true;
    if (is("cycle") || is("cycle-fresh") || is("cycle-target") || is("two-cycles")) cycle();
    frame(is("wrap-expire") ? 6000 : 1000);
    if (is("cycle-fresh") || is("two-cycles")) frame(7200);
    if (is("two-cycles")) cycle();
    if (is("cycle-target")) frame(6000);
    frame();
    if (is("fresh-edge") || is("stale-edge") || is("wrap-expire"))
        advance(100 * ms - (gNowNs - peak) - (is("fresh-edge") ? 1000 : 0));
    if (is("clock-wrap")) assert(gNowNs < peak);
}

static void drive(unsigned delay, bool armed) {
    assert(++gStep < 500 && armed == gWaitArmed);
    syncObservedFromVotes();
    if (!started) {
        if (gear() || gNowNs - boot < 4000 * ms) { advance(delay * ms); return; }
        assert(armed && delay == 50 && !gWakeupCount);
        if (is("clock-wrap")) advance((UINT64_MAX - 20 * ms + 1) - gNowNs);
        if (is("unblank-zero") || is("unblank-max"))
            advance((UINT64_MAX - 17 * ms + unsigned(is("unblank-zero"))) - gNowNs);
        started = true;
        schedule();
        if (!gWoken && !clockHook && !armHook) advance(delay * ms);
        return;
    }
    if (interleaving()) {
        if (polls == 1) waited = true;
        advance(delay * ms);
        return;
    }
    if (!polls) {
        if (is("prearm") || is("prearm-fresh")) {
            assert(armed && delay == 50 && !waited);
            waited = true;
            advance(delay * ms);
            return;
        }
        assert(observedOff && !gear());
        frame(15000, 16);
        gaokun_perf_set_panel_off(false);
        assert(gWoken);
        return;
    }
    if (polls == 1) firstGear = gear();
    if (polls == 1 && is("live-cycle")) {
        // A second, unconsumed overrun precedes the edge. Neither the
        // foreground hold nor its cooldown may move on the new screen.
        frame(15000, 16);
        cycle();
        frame();
        return;
    }
    if (polls == 120) {
        printf("cost=%u tail=%s hold=%u gear=%u renew=%u final=%u wakes=%u frames=%u waitError=%u extension=%u delta=%u\n",
               cost, tail, hold, firstGear, renew, gear(), gWakeupCount, count,
               unsigned((is("prearm") && !waited) || (is("prearm-fresh") && waited)), extension, delta);
        throw StopWorker{};
    }
    assert(delay >= 16);
    advance((delay - 16) * ms);
    frame();
    frame();
    assert(!gWoken);
}
void IOSleep(unsigned delay) { drive(delay, false); }
wait_result_t assert_wait_timeout(event_t ev, int intr, uint32_t delay, uint32_t scale) {
    assert(!gWaitArmed && scale == kMillisecondScale);
    delayMs = delay;
    return fixtureWait(ev, intr, delay, scale);
}
wait_result_t thread_block(thread_continue_t) {
    assert(!gWoken);
    drive(delayMs, true);
    const bool woke = gWoken;
    gWaitArmed = gWoken = false;
    return woke ? THREAD_AWAKENED : THREAD_TIMED_OUT;
}
int main(int argc, char **argv) {
    assert(argc == 3);
    name = argv[1];
    gSplit = !strcmp(argv[2], "split");
    if (is("wrap-peak")) seed = UINT64_MAX;
    if (is("after-zero") || is("wrap-target") || is("wrap-expire")) seed = UINT64_MAX - 1;
    if (is("unblank-zero")) seed = UINT64_MAX - 1;
    if (is("unblank-max")) seed = UINT64_MAX - 2;
    if (wrapRace()) {
        seed = UINT64_MAX - 1;
        native_legacy_swap_accepted_count = UINT32_MAX - 1;
    }
    if (is("clock-wrap") || is("unblank-zero") || is("unblank-max")) gNowNs = UINT64_MAX - 5000 * ms;
    boot = gNowNs;
    seedCount(seed);
    initMockHardware();
    gEpssRegs[0x2000 / 4] = 1;
    gaokun_perf_start();
    assert(gWorkerFn);
    try { gWorkerFn(gWorkerArg, 0); } catch (const StopWorker &) { return 0; }
    return 1;
}
