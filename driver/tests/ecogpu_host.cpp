// SPDX-License-Identifier: BSD-2-Clause-Patent
// Drive the production wait loop, counter validation and HFI decisions.
// Only time, kernel services and device I/O are simulated.
#include "GaokunDcvs.h"
#ifndef GK_ECO_BASELINE
#include "GaokunGpuPerfStats.h"
#endif
#include <stddef.h>
#if __STDC_HOSTED__
#include <assert.h>
#include <stdio.h>
#else
extern "C" int snprintf(char *, size_t, const char *, ...);
#endif

using namespace gaokun;
struct Hfi { bool poisoned = false, pending_header = false; void *cookie = nullptr; };
struct A690GmuDevice {
    bool poisoned = false;
    Hfi hfi{};
    struct { bool completed = true; } startup;
};
struct Device {
    A690GmuDevice gmu;
    struct { bool gx_on = true, vote_status = false, vote_error = false; } gx;
    struct { unsigned gpu_count = 9; struct { unsigned hz; } gpu[9] = {{0}, {270000000}}; } hfi;
};
struct Platform { Device *device; int rsc = 0, io[3]{}; };
struct Panel { bool orderedScan = true, timed = true; } panel, *livePanel = &panel;
bool gaokun_rotation_active() { return true; }
bool dcvsBudget(int, Device &, unsigned level) { return level >= 1 && level <= 6; }
using event_t = void *;
using thread_t = void *;
using wait_result_t = int;
enum { THREAD_UNINT, THREAD_WAITING, THREAD_AWAKENED, THREAD_CONTINUE_NULL, kMillisecondScale };
constexpr int AdrenoHfiSuccess = 0, KERN_SUCCESS = 0;
void thread_set_thread_name(thread_t, const char *) {}
thread_t current_thread() { return nullptr; }
void clear_wait(thread_t, int) {}
void thread_terminate(thread_t) {}
void thread_deallocate(thread_t) {}
bool preemption_enabled() { return true; }
bool ml_get_interrupts_enabled() { return true; }
int kernel_thread_start(void (*)(void *, int), void *, thread_t *) { return 0; }
void IOSleep(unsigned) {}
uint64_t mach_absolute_time();
void absolutetime_to_nanoseconds(uint64_t stamp, uint64_t *out) { *out = stamp * 1000; }
void thread_wakeup(event_t);
int assert_wait_timeout(event_t, int, unsigned, int);
int thread_block(int);
int AdrenoHfiExchange(Hfi *, unsigned, const uint32_t *, unsigned, unsigned, int (*)(void *),
                      uint32_t *, unsigned, size_t *, uint32_t *);
unsigned gaokun_gpuss_temperature(int *);
// Only the ordered and GMU-only paths are modelled here. IFPC stays off.
extern "C" bool gaokun_ifpc_active() { return false; }
extern "C" void gaokun_ifpc_idle_tick(bool) { __builtin_trap(); }
namespace gaokun {
static unsigned panelHz = 120;
unsigned gaokun_runtime_hz() { return panelHz; }
#ifdef GK_ECO_BASELINE
void publishPerfStats(unsigned, bool, unsigned, uint64_t, bool) {}
#else
void publishPerfStats(perfstats::Utilization, unsigned, uint64_t, bool);
#endif
}
static bool frameBudget;
bool PE_parse_boot_argn(const char *key, void *out, int length) {
    if (__builtin_strcmp(key, "gk-dcvs-frame") || length != sizeof(unsigned)) return false;
    *static_cast<unsigned *>(out) = unsigned(frameBudget);
    return true;
}
namespace gaokun::telemetry {
bool accessible(const Platform &, bool needGx = true) { return needGx; }
bool word(int, unsigned index, uint32_t &v) {
    v = index == 0x5180 ? 1 : index == 0x50e8 ? 0xf11 : 0;
    return true;
}
unsigned readCounters(const Platform &, Counters &, bool);
}
#include "GaokunDcvs.inc"
auto startSampler = &dcvs::sample;

#if __STDC_HOSTED__
enum Pattern { Steady, Pulses, Thermal, Cold, FailRise, FailFloor, Anchor, Missing, Rollback, Gap,
               PerfIdle, PerfStall, PerfRollback, PerfBeforeBoundary, PerfBoundary, ThermalVotes };
struct Trace {
    unsigned hz, cycles, jitter;
    bool touch = false;
    static constexpr unsigned start = 2000100, release = 2250100;
    int temp = 410;
    unsigned newCycles = 0;
    Pattern pattern = Steady;
    unsigned tapUs = 0, duration = 10000000;
    bool rejectHotAfterRecovery = false;
};
static Trace trace{};
static struct Replay {
    unsigned now, delay, waits, frames, late, aboveFloor, lastFloor, boost, inputs, rises, bands;
    unsigned attempts, firstVote, early[3];
    uint64_t cyclesLeft, cp, busyTicks;
    bool woke;
} sim;
// Cross 2^32 microseconds just before the first touch or workload change.
static uint64_t clockUs() { return uint64_t(UINT32_MAX) - 2000000 + sim.now; }
uint64_t mach_absolute_time() {
    // At 100 ms report 49 ms, earlier than the last floor poll. XO stays monotonic.
    return clockUs() - (trace.pattern == Rollback && sim.now == 100000 ? 51000 : 0);
}
void thread_wakeup(event_t) { sim.woke = true; }
int assert_wait_timeout(event_t, int, unsigned ms, int) {
    sim.delay = ms * 1000;
    return THREAD_WAITING;
}
// One row per worker wait, starting with the counter anchor. Expected ACKs
// are explicit so a one-poll excursion cannot hide in a band average.
struct ThermalTick {
    int peak;
    unsigned level, mask = 255;
    bool lpm = false, idle = false;
};
static constexpr ThermalTick thermalTicks[] = {
    {410,1}, {410,6}, {600,4}, {599,4}, {625,3}, {624,3}, {600,3},
    {599,4}, {599,4}, {599,6},
    // Re-cross L3, release into LPM, then remove LPM while still warm.
    {625,3}, {624,3}, {625,3}, {624,3}, {624,3}, {624,3,255,true}, {624,4},
    {650,1}, {551,1}, {550,6},
    // One partial mask. A 55.1 C sample breaks the cool rearm streak.
    {410,1,254}, {550,1}, {551,1}, {550,1}, {550,1}, {550,3,255,true}, {550,6},
    // Three misses require real progress, even with fresh input throughout.
    {410,1,254}, {0,1,0}, {410,1,127},
    {550,1,255,false,true}, {550,1,255,false,true}, {550,1,255,false,true},
    {550,6}, {650,1}, {550,6}
};
static constexpr unsigned thermalCount = sizeof(thermalTicks) / sizeof(thermalTicks[0]);
static int temperature() {
    if (trace.pattern == ThermalVotes) {
        assert(sim.waits < thermalCount);
        return thermalTicks[sim.waits].peak;
    }
    if (trace.pattern == Anchor) {
        if (!sim.now) return trace.temp ? trace.temp : dcvs::cool;
        if (trace.temp == dcvs::warmMid) return dcvs::warmMid - 1;
        if (trace.temp == dcvs::hot && sim.now < 125000) return dcvs::cool + 1;
        return dcvs::cool;
    }
    const int sweep[] = {410, 600, 599, 625, 624, 650, 551, 550, 580, 410};
    return trace.pattern == Thermal ? sweep[sim.now / 500000 % 10] : trace.temp;
}
unsigned gaokun_gpuss_temperature(int *peak) {
    *peak = temperature();
    if (trace.pattern == ThermalVotes) return thermalTicks[sim.waits].mask;
    if (trace.pattern == Anchor && !sim.now && !trace.temp) return 254;
    if (trace.pattern == Missing && sim.now == 100000) return 254;
    return 255;
}
unsigned gaokun::telemetry::readCounters(const Platform &, Counters &c, bool checkCp) {
    c.xo = clockUs() * 192 / 10;
    c.busy = sim.busyTicks;
    if (checkCp) c.cp = sim.cp;
    return 0;
}
int AdrenoHfiExchange(Hfi *, unsigned cmd, const uint32_t *req, unsigned count, unsigned,
                      int (*)(void *), uint32_t *, unsigned, size_t *, uint32_t *error) {
    assert(cmd == 30 && count == 3 && req[0] == 1 && req[2] == 0);
    assert(req[1] >= 1 && req[1] <= 6);
    if (trace.pattern == ThermalVotes) {
        assert(!dcvs::st.error);
        assert(sim.waits <= thermalCount);
        assert(req[1] != dcvs::st.current);
        assert(req[1] == (sim.waits == thermalCount ? 1u : thermalTicks[sim.waits].level));
    }
    if (!sim.attempts++) sim.firstVote = sim.now;
    if (trace.rejectHotAfterRecovery && dcvs::st.recoveries && req[1] == 1) {
        // Transport completed, but the reply did not confirm the hot floor vote.
        assert(sim.waits < thermalCount && thermalTicks[sim.waits].peak == dcvs::hot);
        *error = 1;
        return AdrenoHfiSuccess;
    }
    if ((trace.pattern == FailRise && req[1] > 1) ||
        (trace.pattern == FailFloor && req[1] == 1)) return 7;
    if (dcvs::st.current == 1 && req[1] > 1) {
        // All except the first pulse arrive after a fully armed idle wait.
        if (trace.pattern == Pulses && sim.rises) assert(sim.now == sim.rises * 1000000);
        ++sim.rises;
    }
    if (req[1] == 1) sim.lastFloor = sim.now;
    else if (sim.now >= trace.start && !sim.boost) sim.boost = sim.now;
    return AdrenoHfiSuccess;
}
// Fixed cycles per frame, so busy time varies with HFI level, submission
// phase, and actual poll length. Frequencies from board/a690-live.json.
static void advance(unsigned end) {
    const unsigned mhz[] = {0, 270, 410, 500, 547, 606, 640};
    const auto level = dcvs::st.current;
    const auto dt = end - sim.now;
    const auto cycles = uint64_t(dt) * mhz[level];
    const auto active = cycles < sim.cyclesLeft ? cycles : sim.cyclesLeft;
    sim.cp += cycles;
    // Count busy ticks on the same XO edges, even at saturation.
    const auto busyUs = (active + mhz[level] - 1) / mhz[level];
    sim.busyTicks += (sim.now + busyUs) * 192 / 10 - uint64_t(sim.now) * 192 / 10;
    sim.cyclesLeft -= active;
    if (level > 1) sim.aboveFloor += dt;
    if (trace.touch && sim.now >= trace.start && sim.now < trace.release && dt)
        assert(level >= 2);
    sim.now = end;
}
#ifndef GK_ECO_BASELINE
#include "ecogpu_perf_replay.inc"

static int thermalWait() {
    const auto &s = dcvs::st;
    const auto &tick = thermalTicks[sim.waits];
    assert(s.polls == sim.waits && s.changes == sim.attempts);
    assert(s.current == tick.level);
    unsigned level, temp;
    const unsigned peak = gaokun_dcvs_take_thermal_state(&level, &temp);
    assert(level == tick.level && temp == (tick.mask == 255 ? unsigned(tick.peak) : 0u));
    assert(peak == temp && !gaokun_dcvs_take_thermal_state(nullptr, nullptr));
    if (tick.mask != 255) {
        assert(s.reason == dcvs::Invalid && s.invalidReason == 7);
        const bool third = sim.waits >= 2 && thermalTicks[sim.waits - 1].mask != 255 &&
                           thermalTicks[sim.waits - 2].mask != 255;
        assert(sim.delay == (third ? 200000u : panel.orderedScan ? 50000u : 25000u));
    }
    if (s.cooling || tick.idle) assert(!s.wakeArmed);
    if (tick.idle) assert(!s.recoveries);
    if (++sim.waits == thermalCount) {
        dcvs::put(dcvs::st.stop, 1);
        return 0;
    }
    const auto &next = thermalTicks[sim.waits];
    sim.woke = false;
    sim.cyclesLeft = next.idle ? 0 : 1ULL << 40;
    advance(sim.now + sim.delay);
    gaokun_dcvs_set_low_power(next.lpm);
    gaokun_dcvs_notify_input();
    if (!next.idle) {
        gaokun_dcvs_observe_fence_complete(9000);
        gaokun_dcvs_notify_submit();
    }
    return sim.woke ? THREAD_AWAKENED : 0;
}
#endif

int thread_block(int) {
#ifndef GK_ECO_BASELINE
    if (trace.pattern == ThermalVotes) return thermalWait();
#endif
    unsigned level, temp;
    gaokun_dcvs_thermal_state(&level, &temp);
    if (dcvs::st.polls && dcvs::st.polls <= 3) sim.early[dcvs::st.polls - 1] = level;
    const bool missing = trace.pattern == Missing && sim.now == 100000;
    assert(level == dcvs::st.current && (!dcvs::st.polls || int(temp) == (missing ? 0 : temperature())));
    if (temp >= dcvs::warm) assert(level <= 4);
    if (temp >= dcvs::warmMid) assert(level <= 3);
    if (temp >= dcvs::hot) assert(level == 1);
    if (trace.pattern == Thermal && sim.now % 500000 >= 400000) {
        const unsigned expected[] = {6, 4, 6, 3, 4, 1, 1, 6, 6, 6};
        const auto band = sim.now / 500000;
        assert(level == expected[band % 10]);
        sim.bands |= 1u << band;
    }
    if (trace.pattern == Pulses && sim.now % 1000000 >= 450000)
        assert(level == 1);
#ifndef GK_ECO_BASELINE
    if (trace.pattern >= PerfIdle && trace.pattern <= PerfBoundary) return perfWait();
#endif
    sim.woke = false;
    unsigned end = sim.now + sim.delay + (++sim.waits * 7919u) % (trace.jitter + 1);
    // Distinguish a delayed dispatch with no useful counter pair from
    // a long idle interval in which all floor polls ran normally.
    if (trace.pattern == Gap && sim.now == 50000) end += 1800000000;
    if (end > trace.duration) end = trace.duration;
    // Present and touch clocks are independent of each other and the polls.
    for (;;) {
        const auto frame = trace.hz ? unsigned((sim.frames + 1) * 1000000ULL / trace.hz) : UINT32_MAX;
        const auto input = trace.tapUs ? trace.tapUs : trace.start + unsigned(sim.inputs * 1000000ULL / 120);
        const bool touch = input <= frame && (trace.tapUs ? !sim.inputs : trace.touch && input <= trace.release);
        const auto next = touch ? input : frame;
        if (next > end) break;
        advance(next);
        if (touch) {
            ++sim.inputs;
            gaokun_dcvs_notify_input();
        } else {
            ++sim.frames;
            if (trace.pattern == Pulses && next % 1000000 >= 250000) continue;
            if (sim.cyclesLeft) ++sim.late;
            sim.cyclesLeft += trace.newCycles && next >= trace.start ? trace.newCycles : trace.cycles;
            gaokun_dcvs_notify_submit();
        }
        if (sim.woke) break;
    }
    if (!sim.woke) advance(end);
    if (sim.now == trace.duration) dcvs::put(dcvs::st.stop, 1);
    return sim.woke ? THREAD_AWAKENED : 0;
}
static void drive(bool cp, Trace work) {
    trace = work;
    sim = {};
    panel.orderedScan = cp;
    dcvs::st = {};
    dcvs::st.stage = dcvs::Running;
    dcvs::st.high = dcvs::st.current = dcvs::floorLevel;
    Device device{};
    device.gmu.hfi.cookie = &device.gmu;
    Platform platform{&device};
    if (work.pattern == Cold || work.pattern == Anchor) {
        // The journal sampler is a one-shot. Three idle pairs alone
        // cannot publish the worker. The fourth pair has real work.
        dcvs::st = {};
        char rows[2][96]{};
        for (unsigned i = 0; i <= 4; ++i) {
            const auto us = mach_absolute_time() - (4 - i) * 50000;
            telemetry::Counters v{};
            v.xo = us * 192 / 10;
            v.cp = us * 270;
            v.busy = i == 4 ? 19200 : 0;
            assert(dcvs::sample(platform, rows, 0, 255, 410, v, us) == 2);
            assert(dcvs::st.stage == (i == 4 ? dcvs::Running : dcvs::Sampling));
            assert(!dcvs::st.changes && !sim.attempts);
        }
    }
    dcvs::run(&platform, 0);
    const auto &s = dcvs::st;
#ifndef GK_ECO_BASELINE
    if (work.rejectHotAfterRecovery) {
        assert(s.stage == dcvs::Failed && s.error == 103 && s.fwError == 1);
        assert(s.reason == dcvs::Cooling && s.current == 6 && s.changes + 1 == sim.attempts);
        assert(s.bad == 4 && s.recoveries == 1 && !s.wakeArmed && s.polls == sim.waits);
        unsigned level = 99, temp = 99;
        const auto peak = gaokun_dcvs_take_thermal_state(&level, &temp);
        assert(!peak && !level && !temp);
        return;
    }
#endif
    if (work.pattern == FailRise || work.pattern == FailFloor) {
        // A failed exchange is uncertain. No replay or speculative
        // cleanup vote. Keep the last ACK and withdraw thermal state.
        const bool up = work.pattern == FailRise;
        assert(!s.bad && s.stage == dcvs::Failed && s.error == 7);
        assert(s.current == (up ? 1u : 2u) && s.changes == unsigned(!up));
        assert(sim.firstVote == trace.start && sim.attempts == (up ? 1u : 2u));
        unsigned level = 99, temp = 99;
        gaokun_dcvs_thermal_state(&level, &temp);
        assert(!level && !temp && !s.wakeArmed);
        return;
    }
    const unsigned bad = work.pattern == ThermalVotes ? 4u : work.pattern == Rollback ? 2u :
        unsigned(work.pattern == Missing || work.pattern == Gap || work.pattern == PerfStall);
    assert(s.bad == bad && !s.error && s.stage == dcvs::Retired && s.current == 1);
    if (bad) assert(s.invalidReason == (work.pattern == Missing || work.pattern == ThermalVotes ? 7u : 6u));
}

static void singleTouches(bool baseline) {
    // One report, no frames or follow-up inputs. A report consumed during
    // cooling must not be replayed when three trustworthy pairs return.
    auto tap = [](Pattern pattern, unsigned us) {
        drive(true, {0, 0, 0, false, pattern == Anchor ? 0 : dcvs::cool, 0, pattern, us, us + 500000});
        assert(sim.inputs == 1);
    };
    const unsigned phases[] = {1, 25000, 49999, 50000};
    unsigned longest = 0;
    for (auto phase : phases) {
        const unsigned at = 1800000000 + phase; // 30 minutes of floor polls on virtual time
        tap(Steady, at);
        assert(sim.firstVote == at && sim.attempts == 2 && dcvs::st.high == 2);
        assert(sim.lastFloor == at + 3 * 36000); // Three low polls precede idle expiry.
        if (sim.lastFloor - at > longest) longest = sim.lastFloor - at;
    }
    printf("M9 idle_30min phases=4 tap_us=0 max_floor_us=%u votes=2\n", longest);
    const Pattern faults[] = {Anchor, Missing, Rollback, Gap};
    for (auto pattern : faults) {
        const unsigned release = pattern == Anchor ? 150000 : pattern == Missing ? 250000 :
                                 pattern == Rollback ? 300000 : 1800250000;
        tap(pattern, pattern == Gap ? release - 150000 : release - 100000);
        const auto blockedVotes = sim.attempts;
        if (!baseline || pattern != Anchor) assert(!blockedVotes);
        unsigned worst = 0;
        for (auto phase : phases) {
            const auto at = release - 50000 + phase;
            tap(pattern, at);
            if (!baseline || pattern != Anchor) {
                assert(sim.firstVote == release && sim.attempts == 2 && dcvs::st.high == 2);
                // Quiet can beat the third low poll if the tap preceded recovery.
                const auto floor = release + 2 * 36000 >= at + dcvs::idleUs ? 2u : 3u;
                assert(sim.lastFloor == release + floor * 36000);
            }
            if (sim.firstVote - at > worst) worst = sim.firstVote - at;
        }
        tap(pattern, release + 1);
        assert(sim.firstVote == release + 1 && sim.attempts == 2);
        printf("M9 %s blocked_votes=%u max_tap_us=%u post_us=%u votes=%u\n",
               pattern == Anchor ? "anchor-loss" : pattern == Missing ? "sensor-loss" :
               pattern == Rollback ? "rollback" : "gap_30min",
               blockedVotes, worst, sim.firstVote - release - 1, sim.attempts);
    }
}

#ifndef GK_ECO_BASELINE
// A producer can publish after the worker sampled its stamps but before
// it armed the wait. Use identical low 32 bits in two distinct epochs.
static void wakeEpoch() {
    using namespace gaokun::dcvs;
    const unsigned bits[] = {WakeInput, WakeSubmit, WakeLpm, WakePanel};
    for (auto bit : bits) {
        sim = {};
        sim.now = 2000200;
        st = {};
        st.stage = Running;
        st.current = floorLevel;
        const auto current = mach_absolute_time();
        const auto prior = current - (1ULL << 32);
        assert(prior && prior != current && uint32_t(prior) == uint32_t(current));
        st.inputStamp = st.submitStamp = prior;
        if (bit == WakeInput) gaokun_dcvs_notify_input();
        if (bit == WakeSubmit) gaokun_dcvs_notify_submit();
        if (bit == WakeLpm) gaokun_dcvs_set_low_power(true);
        if (bit == WakePanel) gaokun_dcvs_set_panel_off(true);
        assert(!sim.woke && !st.wakePending);
        assert(st.inputStamp == (bit == WakeInput ? current : prior));
        assert(st.submitStamp == (bit == WakeSubmit ? current : prior));
        sleepOrWake(50, bit, prior, prior, 0, 0, current - idleUs);
        assert(!sim.waits && st.wakes == 1 && !st.wakeArmed && !st.wakePending);
    }
    puts("M9 pre-arm wake: input/submit epochs, LPM and panel passed");
}
#endif

int main(int argc, char **) {
    // At startup the first submit precedes the second counter anchor.
    // Once armed, a single touch wakes immediately, including on HFI failure.
    drive(true, {60, 90000, 0, false, 410, 0, Cold});
    assert(sim.firstVote == 50000 && sim.attempts == 2 && !sim.late);
    const Pattern failures[] = {FailRise, FailFloor};
    for (auto failure : failures)
        drive(true, {0, 0, 0, true, 410, 0, failure});
    // The optional comparison build reports the old worker's residency.
    const bool baseline = argc > 1;
    singleTouches(baseline);
#ifndef GK_ECO_BASELINE
    wakeEpoch();
    performanceReplay();
    frameBudget = true;
    for (unsigned cp = 0; cp <= 1; ++cp) {
        Trace thermal{0, 0, 0, false, 410, 0, ThermalVotes};
        drive(cp, thermal);
        const auto &s = dcvs::st;
        assert(sim.waits == thermalCount && s.recoveries == 1 && s.changes == sim.attempts);
        unsigned votes = 1; // Final shutdown floor after the last acknowledged boost.
        for (unsigned i = 1; i < thermalCount; ++i)
            votes += thermalTicks[i].level != thermalTicks[i - 1].level;
        assert(sim.attempts == votes);
        printf("%s thermal transitions: polls=%u votes=%u bad=%u recoveries=%u\n",
               cp ? "M9" : "GMU", s.polls, sim.attempts, s.bad, s.recoveries);
        thermal.rejectHotAfterRecovery = true;
        drive(cp, thermal);
        printf("%s thermal transitions: rejected hot floor attempts=%u acks=%u last=%u\n",
               cp ? "M9" : "GMU", sim.attempts, s.changes, s.current);
    }
    // The same 30-minute floor wait crosses a 32-bit clock boundary.
    // A new input must wake immediately, once, in both frame budget modes.
    for (unsigned mode = 0; mode <= 1; ++mode) {
        frameBudget = mode != 0;
        const unsigned phases[] = {1u, 49999u};
        for (unsigned phase : phases) {
            const unsigned at = 1800000000u + phase;
            drive(true, {0, 0, 0, false, 410, 0, Steady, at, at + 500000});
            const auto &s = dcvs::st;
            assert(s.frameBudgetOn == mode && s.wakes == 1 && s.demand == 1);
            assert(sim.inputs == 1 && sim.firstVote == at && sim.attempts == 2);
            assert(s.high == (mode ? dcvs::kInteractiveFloorLv : 2u));
            assert(sim.lastFloor == at + (mode ? 360000u : 108000u));
        }
        printf("M9 frame=%u idle_30min phases=2 high=%u floor_us=%u wakes=%u\n",
               mode, dcvs::st.high, sim.lastFloor - sim.firstVote, dcvs::st.wakes);
    }
    frameBudget = false;
#endif
    const unsigned rates[] = {24, 30, 60, 120}, delays[] = {0, 3000, 9000};
    if (!baseline) {
        dcvs::ReadingWindow w{{{}, 1050000}, {{}, 1000000}};
        assert(!w.reference(1040000, true)); // rollback, not an early wake
        assert(w.reference(1050000, true) == &w.prev);
        assert(!w.canEarlyWake(UINT64_MAX, true));
        w.record({{}, 1040000}, true);
        assert(!w.prev.us && !w.canEarlyWake(50000, true));
    }
    for (unsigned cp = 0; cp <= 1; ++cp) {
        const auto &s = dcvs::st;
        // The journal qualified at 41 C. Only the worker's first anchor
        // loses a sensor (0), sees hot, or enters the L3 cap. Same work
        // as the cool control, with no subsequent counter errors.
        const int initial[] = {dcvs::cool, 0, dcvs::hot, dcvs::warmMid};
        for (int t : initial) {
            drive(cp, {120, 1800000, 0, false, t, 0, Anchor});
            printf("%s anchor=%d first_us=%u levels=%u/%u/%u\n", cp ? "M9" : "GMU",
                   t, sim.firstVote, sim.early[0], sim.early[1], sim.early[2]);
            if (baseline) continue;
            if (!t) assert(sim.firstVote == (cp ? 150000u : 70000u));
            else if (t == dcvs::hot) assert(sim.firstVote == (cp ? 150000u : 145000u));
            else {
                assert(sim.firstVote == (cp ? 50000u : 20000u));
                if (t == dcvs::warmMid)
                    assert(sim.early[0] == 3 && sim.early[1] == 3 && sim.early[2] == 4);
                else assert(sim.early[0] >= 4);
            }
        }
        const unsigned bands[] = {16, 28};
        for (unsigned end : bands) {
            unsigned votes = 0, polls = 0, runs = 0;
            uint64_t above = 0;
            for (auto hz : rates) for (auto delay : delays)
                for (unsigned load = end == 16 ? 4 : 17; load <= end; ++load) {
                    drive(cp, {hz, 2700000u * load / hz, delay});
                    assert(!sim.late);
                    if (!baseline && end == 16)
                        assert(s.changes == 2 && s.high == 2 && sim.lastFloor < 1000000);
                    votes += s.changes;
                    above += sim.aboveFloor;
                    polls += s.polls;
                    ++runs;
                }
            printf("%s %u..%u%%: %u runs, %u votes, %u polls, %llu us above floor\n",
                   cp ? "M9" : "GMU", end == 16 ? 4u : 17u, end, runs, votes, polls,
                   static_cast<unsigned long long>(above));
        }
        // Standby, then isolated 120 Hz touch, then touch over 24 Hz media.
        drive(cp, {0, 0, 3000});
        assert(!s.changes && !s.wakes && !sim.aboveFloor);
        drive(cp, {0, 0, 3000, true});
        assert(sim.boost == trace.start && s.changes == 2 && s.high == 2);
        assert(sim.lastFloor <= trace.release + dcvs::idleUs + 40000);
        drive(cp, {24, 1687500, 3000, true});
        assert(!sim.late);
        printf("%s touch over media: %u votes, %u us above floor\n",
               cp ? "M9" : "GMU", s.changes, sim.aboveFloor);
        if (!baseline) {
            assert(sim.boost == trace.start && s.changes == 4 && s.high == 2);
            assert(sim.lastFloor > trace.release && sim.lastFloor < trace.release + 500000);
        }
        // A settled stream can grow without touch. Confirm sustained
        // moderate work, and never make a heavy burst wait for history.
        drive(cp, {120, 90000, 0, false, 410, 540000});
        assert(sim.boost && sim.boost <= trace.start + 300000 && !sim.late);
        drive(cp, {120, 90000, 3000, false, 410, 1800000});
        assert(sim.boost && sim.boost <= trace.start + 100000 && s.high >= 4 && !sim.late);
        unsigned maxMid = 0, maxBurst = 0;
        const unsigned loads[] = {20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 50, 70, 90};
        for (auto hz : rates) for (auto delay : delays) for (auto load : loads) {
            drive(cp, {hz, 2700000u * 4 / hz, delay, false, 410, 2700000u * load / hz});
            assert(sim.boost && !sim.late);
            auto &worst = load < 30 ? maxMid : maxBurst;
            if (sim.boost - trace.start > worst) worst = sim.boost - trace.start;
            if (!baseline && load < 30) {
                // Above the quiet band, alternating spans around 20%
                // must still qualify. The old worker could stay at L2
                // even before the change, with no new rising edge.
                drive(cp, {hz, 2700000u * 15 / hz, delay, false, 410, 2700000u * load / hz});
                assert(sim.boost && sim.boost <= trace.start + 600000 && !sim.late);
            }
        }
        assert(maxMid <= (cp ? 550000u : 125000u) && maxBurst <= (cp ? 100000u : 70000u));
        printf("%s worst rise: moderate %u us, burst %u us\n", cp ? "M9" : "GMU", maxMid, maxBurst);
        const unsigned pulses[] = {540000, 1800000};
        for (auto cycles : pulses) {
            drive(cp, {120, cycles, 9000, false, 410, 0, Pulses});
            assert(sim.rises == 10 && !sim.late);
        }
        drive(cp, {60, 7200000, 9000, false, 410, 0, Thermal});
        assert(sim.bands == (1u << 20) - 1);
        const int temps[] = {410, dcvs::warm, dcvs::warmMid, dcvs::hot};
        for (int t : temps) {
            drive(cp, {60, 7200000, 3000, false, t});
            assert(s.high == (t == dcvs::hot ? 1u : t == dcvs::warmMid ? 3u : t == dcvs::warm ? 4u : 6u));
        }
    }
}
#endif
