// SPDX-License-Identifier: BSD-2-Clause-Patent
// Drive the real worker through mock waits. One process per schedule.
#include <kern/clock.h>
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

extern "C" int gaokun_cpu8_online() { return 1; }
extern "C" void gaokun_dcvs_notify_input() {}
extern "C" void gaokun_perf_set_low_power(bool);
void mock_perf_published() {}

static const char *name;
static bool is(const char *s) { return !strcmp(s, name); }
static unsigned waitMs, polls, first, highMs, burstMs, lastAboveLight, frames;
static uint64_t origin, nextFrame;
static unsigned postCalls;
static bool inject;
static unsigned pGear() { return gEpssRegs[0x2320 / 4]; }
static unsigned eGear() { return gEpssRegs[0x1320 / 4]; }
static constexpr uint64_t ms = 1000000;
static void advance(uint64_t ns) {
    gNowNs += ns;
    gCpuIdle += unsigned(ns / 1000);
    for (auto &idle : gIdle) idle += ns * 24 / 1000;
}
static void frame(uint64_t end, unsigned costUs, unsigned flushUs = 500) {
    const auto start = end - 1000ULL * costUs;
    assert(end <= gNowNs && costUs >= flushUs);
    gaokun_frame_timing(start, start + 1000ULL * flushUs, end);
    ++frames;
}
static void temp(unsigned t) {
    for (unsigned i = 1; i <= 9; ++i) gTsensRegs[0xa0 / 4 + i] = t ? (1u << 21) | t : 0;
}
static void cap(unsigned limit) {
    assert(eGear() <= limit && pGear() <= limit);
    assert(gEpssRegs[0x90 / 4] <= (limit <= 1 ? 0u : limit == 2 ? 1u : 2u));
}
static void pair(bool target = false) {
    advance(16 * ms);
    frame(gNowNs, target ? 11500 : 15000);
    advance(8 * ms);
    frame(gNowNs, is("peak-target") ? 6000 : 1000);
}
extern "C" unsigned gaokun_dcvs_take_thermal_state(unsigned *level, unsigned *temp) {
    // This hook runs after the frame snapshot, before arming the next wait.
    if (inject) {
        inject = false;
        for (unsigned i = 0; i < 4; ++i) pair();
        origin = gNowNs;
    } else if (origin) {
        ++postCalls;
    }
    return fixtureThermal(level, temp);
}
static void done() {
    printf("%s %s first=%u final=%u highMs=%u burstMs=%u lastAboveLight=%u wakes=%u polls=%u frames=%u\n",
           name, gSplit ? "split" : "coupled", first, pGear(), highMs, burstMs,
           lastAboveLight, gWakeupCount, polls, frames);
    throw StopWorker{};
}
static void drive(unsigned delay, bool armed) {
    assert(++gStep < 2000 && armed == gWaitArmed);
    syncObservedFromVotes();
    if (!origin) {
        if (pGear() || eGear() || gNowNs < 5 * 1000 * ms) { advance(delay * ms); return; }
        assert(armed && delay == 50 && !gWakeupCount);
        if (is("prearm")) { inject = true; advance(delay * ms); return; }
        if (is("blank")) gaokun_perf_set_panel_off(true);
        if (is("lpm")) gaokun_perf_set_low_power(true);
        if (is("yield")) { gMockGpuLevel = 5; gMockGpuTemp = 580; }
        if (is("loss")) temp(0);
        if (is("hysteresis") || is("recover-hot")) { gMockGpuPeak = 730; gMockGpuTemp = 706; }
        if (is("single")) { advance(16 * ms); frame(gNowNs, 15000); }
        else pair(is("target"));
        assert(gWoken && gWakeupCount == 1);
        origin = gNowNs;
        return;
    }

    const unsigned t = unsigned((gNowNs - origin) / ms);
    if (is("prearm") && !postCalls) {
        assert(!pGear() && !t && delay == 50);
        advance(delay * ms);
        return;
    }
    if (!polls++) first = pGear();
    assert(postCalls == polls);
    for (unsigned lane = 1; lane < 4; ++lane) {
        assert(gEpssRegs[0x1320 / 4 + lane] == eGear());
        assert(gEpssRegs[0x2320 / 4 + lane] == pGear());
    }
    if (is("recover-hot") && t <= 80) {
        // Only the initial pair is heavy. Release the G1 clamp one step
        // at a time while the original 500 ms frame hold is still live.
        static constexpr unsigned release[] = {705, 665, 625, 585};
        cap(1 + t / 20);
        if (!t) assert(!gMockGpuPeak && gLastPThrottled);
        if (t < 80) gMockGpuTemp = release[t / 20];
    }
    bool missing = false;
    if (is("recover-loss") || is("expired-loss")) {
        const unsigned resume = is("expired-loss") ? 2020 : 70;
        if (t == 0) temp(0);
        if (t && t < resume) {
            missing = true;
            cap(0);
            assert(delay == 50 && armed);
            if (t + delay == resume) temp(400);
        }
        if (t == resume) assert(pGear() == (first == 1 || is("expired-loss") ? 1u : 4u));
        if (is("expired-loss") && t >= resume) cap(1);
    }
    if (is("fallback") && gSplit) {
        // Drop the P Mach sample, then rebase it. HOST_CPU_LOAD_INFO
        // couples E/P while the split sample is unavailable.
        if (t == 40) gPOnline = false;
        if (t >= 60 && t <= 200) assert(eGear() == pGear());
        if (t == 200) gPOnline = true;
        if (t == 10000) assert(!eGear() && pGear());
    }
    if (is("sweep") || is("hysteresis")) {
        static constexpr unsigned temperatures[] = {610,650,690,730,706,705,666,665,626,625,586,585};
        static constexpr unsigned caps[] =          {  4,  3,  2,  1,  1,  2,  2,  3,  3,  4,  4,  5};
        if (polls == 1) {
            if (is("hysteresis")) { cap(1); assert(!gMockGpuPeak && gLastPThrottled); }
        } else {
            const unsigned i = polls - 2;
            cap(caps[i]);
            if (is("hysteresis") && i <= 4) cap(1);
            if (i == 11) done();
        }
        if (is("sweep")) temp(temperatures[polls - 1]);
        else {
            // CPU sensor loss cannot clear an already latched GPU peak.
            temp(polls <= 3 ? 0 : 400);
            gMockGpuTemp = temperatures[polls - 1];
        }
        pair();
        return;
    }
    if (is("blank") || is("loss") || is("lpm") || is("yield")) {
        const unsigned limit = is("blank") || is("loss") ? 0 : 3;
        cap(limit);
        if (t >= 2400) {
            if (!is("yield") && !is("lpm")) assert(gWakeupCount == 1);
            else assert(gWakeupCount <= polls);
            done();
        }
        // Sixteen milliseconds of work per pair. No synthetic wakes.
        const auto wakes = gWakeupCount;
        advance(8 * ms);
        frame(gNowNs, 7200);
        advance(8 * ms);
        frame(gNowNs, 1000);
        assert(gWakeupCount - wakes <= 1);
        // A timed wait can stretch the gap to 12 or 42 ms. Anchor the
        // next 7.2 ms overrun to an 8 ms gap even when wakes are masked.
        if (!gWoken) {
            assert(delay > 16);
            advance((delay - 16) * ms);
            frame(gNowNs, 1000);
        }
        return;
    }
    if (is("stop") || is("prearm")) {
        if (t >= 2000) { cap(0); assert(gWakeupCount == unsigned(!is("prearm"))); done(); }
    } else {
        if (!missing) assert(delay == 20 && pGear() >= 1);
        if (t >= 10000) {
            const unsigned extra = is("renew") ? 7u : is("direct") ? 1u : 0u;
            assert(gWakeupCount == 1u + (first == 1 ? extra : 0u));
            done();
        }
    }
    if (pGear() >= 4) highMs += delay;
    if (pGear() == 5) burstMs += delay;
    if (pGear() > 1) lastAboveLight = t + delay;
    advance(delay * ms);
    if (is("stop") || is("prearm")) return;
    const unsigned hz = is("mid60") ? 60 : 120;
    // Timestamps preserve physical spacing across worker poll boundaries.
    const bool renew = is("renew") && t < 2800 && t % 400 == 380;
    const bool direct = is("direct") && t == 100;
    if (renew && first > 1) assert(pGear() >= 4);
    const auto lastFrame = (gNowNs - origin) * hz / 1000000000ULL;
    while (origin + (nextFrame + 1) * 1000000000ULL / hz <= gNowNs) {
        const auto end = origin + ++nextFrame * 1000000000ULL / hz;
        const bool over = (renew && nextFrame + 1 == lastFrame) || (direct && nextFrame == lastFrame);
        frame(end, over ? 7200 : is("calm") ? 1000 : hz == 60 ? 10000 : 5000);
    }
    assert(gWoken == ((renew || direct) && first == 1));
}
void IOSleep(unsigned delay) { drive(delay, false); }
wait_result_t assert_wait_timeout(event_t ev, int intr, uint32_t delay, uint32_t scale) {
    assert(scale == kMillisecondScale && !gWaitArmed);
    waitMs = delay;
    return fixtureWait(ev, intr, delay, scale);
}
wait_result_t thread_block(thread_continue_t) {
    assert(!gWoken);
    drive(waitMs, true);
    const bool woke = gWoken;
    gWaitArmed = gWoken = false;
    return woke ? THREAD_AWAKENED : THREAD_TIMED_OUT;
}
int main(int argc, char **argv) {
    assert(argc == 3);
    name = argv[1];
    gSplit = !strcmp(argv[2], "split");
    initMockHardware();
    gEpssRegs[0x2000 / 4] = 1;
    gaokun_perf_start();
    assert(gWorkerFn);
    try { gWorkerFn(gWorkerArg, 0); } catch (const StopWorker &) { return 0; }
    return 1;
}
