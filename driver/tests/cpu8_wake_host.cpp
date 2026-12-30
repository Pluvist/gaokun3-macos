// SPDX-License-Identifier: BSD-2-Clause-Patent
// Reuse the real worker and governor with the host fixture's clock and LUTs.
#include <stdlib.h>
#include <kern/clock.h>
#define main originalScenario
#define mock_host_statistics originalStats
#define assert_wait_timeout originalWait
#define thread_wakeup originalWake
#define clear_wait originalClear
#define thread_block originalBlock
#define IOSleep originalSleep
#include "perf_fixture.inc"
#undef IOSleep
#undef thread_block
#undef clear_wait
#undef thread_wakeup
#undef assert_wait_timeout
#undef mock_host_statistics
#undef main

namespace boot {
static int gk8_smc(uint64_t, uint64_t, uint64_t, uint64_t);
static int gk8_prepare(uint64_t *entry, uint64_t *box) {
    *entry = 4096;
    *box = 256;
    return 1;
}
static int gk8_wait_ack();
static int gk8_wait_off();
static void gk8_signal(uint64_t);
#define GK8_IMPLEMENTATION 1
#include "GaokunCpu8.h"
#undef GK8_IMPLEMENTATION

struct Pen {
    unsigned calls = 0, launches = 0, parks = 0, reads = 0, offReads = 0;
    int before = GK8_OFF, rc = 0, afterPark = GK8_OFF;
    uint64_t ack = GK8_TARGET, ticks = 0, stride = 1;
} pen;
static uint32_t gk8_wait_ticks;
static uint64_t gk8_observed;
static uint64_t gk8_ticks() { return pen.ticks += pen.stride; }
static uint64_t gk8_read_ack() { ++pen.reads; return pen.ack; }
static void gk8_signal(uint64_t cmd) { assert(cmd == GK8_PARK); ++pen.parks; }
static int gk8_smc(uint64_t fn, uint64_t target, uint64_t entry, uint64_t context) {
    ++pen.calls;
    if (fn == GK8_VERSION) return 0x10000;
    if (fn == GK8_FEATURES) return 0;
    assert(target == GK8_TARGET && !context);
    if (fn == GK8_CPU_ON) {
        assert(entry == 4096);
        ++pen.launches;
        return pen.rc;
    }
    assert(fn == GK8_AFFINITY);
    if (!pen.launches || pen.rc) return pen.before;
    if (!pen.parks) return 0;
    ++pen.offReads;
    return pen.afterPark;
}
#include "cpu8_wait.inc"

static void check(Pen initial, const char *reason, unsigned mode = GK8_FULL, int eligible = 1) {
    pen = initial;
    gk8_report r{};
    gk8_run(&r, mode, eligible);
    assert(r.reason && !strcmp(r.reason, reason));
    assert(r.admit == !strcmp(reason, "ready"));
    assert(pen.launches == unsigned(r.issued) && pen.launches <= 1);
    assert(pen.parks == unsigned(r.issued && !r.rc && !r.admit));
    const unsigned calls = pen.calls;
    gk8_run(&r, GK8_FULL, 1);
    assert(pen.calls == calls); // a late ACK cannot cause another launch
}
static void admission() {
    gk8_report disabled{};
    for (unsigned mode : {0u, 3u}) gk8_run(&disabled, mode, 1);
    assert(!disabled.mode && !pen.calls);
    for (unsigned base : {0u, 4096u, 8192u}) {
        assert(gk8_lane(base, 0, 0) && gk8_lane(base, 1, 1));
        assert(bool(gk8_lane(base, 1, 0)) == (base != 4096));
    }
    assert(gk8_ack_valid(0x100) && gk8_ack_valid(0x101));
    assert(!gk8_ack_valid(0) && !gk8_ack_valid(0x102) && !gk8_ack_valid(0x201));
    check({}, "topology", GK8_FULL, 0);
    assert(!pen.calls);
    for (int state : {0, 2, -1}) {
        Pen p;
        p.before = state;
        check(p, "affinity");
        assert(!pen.launches && !pen.reads);
    }
    check({}, "ready");
    assert(pen.reads == 1 && !pen.parks);
    check({}, "probed", GK8_PROBE);
    assert(pen.offReads == 1);
    Pen p;
    p.rc = -1;
    check(p, "rejected");
    assert(!pen.reads && !pen.parks);
    p.rc = 0;
    p.ack = 0x102;
    check(p, "no-ack");
    assert(pen.reads == 1);
    p.ack = 0;
    p.afterPark = 2;
    p.stride = 0; // frozen clock must not spin forever
    check(p, "off-timeout");
    assert(pen.reads == 500000 && pen.offReads == 4096 && gk8_wait_ticks == 0);
    p.stride = 400000;
    check(p, "off-timeout");
    assert(pen.reads == 2 && pen.offReads == 2 && gk8_wait_ticks == 1600000);
    puts("PASS admission: one-shot CPU_ON, ACK, PARK and time/iteration bounds");
}
} // namespace boot

// Exercise the actual Edge migration veto, not a model of the run queue.
namespace edge {
enum { PSET_AMP_E, PSET_AMP_P, TH_BUCKET_SHARE_DF = 3 };
using sched_bucket_t = unsigned;
struct Pset {
    unsigned pset_type, available, pset_runnable_depth[6];
    bool recommended;
};
using processor_set_t = Pset *;
static unsigned level;
static unsigned sched_daemon_ecore_level() { return level; }
static bool pset_is_recommended(Pset *p) { return p->recommended; }
static unsigned pset_available_cpu_count(Pset *p) { return p->available; }
#define os_atomic_load(ptr, order) __atomic_load_n(ptr, __ATOMIC_RELAXED)
#include "daemon_stays.inc"
#undef os_atomic_load
static void placement() {
    Pset e{PSET_AMP_E, 0, {}, true}, p{PSET_AMP_P, 4, {}, true};
    const auto stays = [&] { return sched_daemon_ecore_stays(&e, &p, TH_BUCKET_SHARE_DF); };
    for (unsigned count : {3u, 4u}) {
        e.available = count;
        e.pset_runnable_depth[TH_BUCKET_SHARE_DF] = count - 1;
        level = 0;
        assert(!stays());
        for (level = 1; level <= 2; ++level) {
            assert(stays());
            assert(!sched_daemon_ecore_stays(&p, &e, TH_BUCKET_SHARE_DF));
            e.recommended = false;
            assert(!stays());
            e.recommended = true;
            ++e.pset_runnable_depth[TH_BUCKET_SHARE_DF];
            assert(!stays()); // at capacity the veto must not suppress a spill
            --e.pset_runnable_depth[TH_BUCKET_SHARE_DF];
        }
    }
    puts("PASS edge: 3/4 E-cores, disabled, recommended and spill boundaries");
}
} // namespace edge

static const char *scenario;
static bool test(const char *name) { return !strcmp(scenario, name); }
static unsigned gear() { return gEpssRegs[0x2320 / 4]; }
static unsigned reads, probes, waitMs, quiet, startReads, startArms;
static uint64_t startNs, firedNs;
static bool online;
static event_t waitEvent;
static void fail(const char *why) {
    fprintf(stderr, "FAIL %s: %s\n", scenario, why);
    exit(1);
}
static void advance(unsigned ms) {
    gNowNs += uint64_t(ms) * 1000000;
    gCpuIdle += ms;
}
extern "C" int gaokun_cpu8_online() { ++probes; return online; }
extern "C" void gaokun_dcvs_notify_input() {}
void mock_perf_published() {}
static void media() {
    firedNs = gNowNs;
    gaokun_perf_notify_media_burst(1);
}
static bool beforeArmFrame() { return test("pre-heavy") || test("pre-heavy-light"); }
static bool agedPair() { return test("pair-fresh") || test("pair-expired") || test("both-expired"); }
static bool agedSingle() { return test("heavy-fresh") || test("heavy-expired"); }
static bool train() {
    return test("target-light") || test("over-target-light") || test("fast-over") ||
           test("target-remains") || test("gpu-yield") || test("hot-pair") || test("consume-once");
}
static void trainFrames() {
    const auto present = [](unsigned costUs) {
        gaokun_frame_timing(gNowNs - 1000u * costUs, gNowNs - 500000, gNowNs);
    };
    advance(16);
    firedNs = gNowNs;
    present(test("target-light") || test("fast-over") ? 11500 : 15000);
    assert(gWoken);
    advance(8);
    if (test("over-target-light") || test("target-remains") || test("fast-over")) {
        // At 120 Hz 7.2 ms overruns the deadline while 6 ms only meets the
        // target. Retain the class with its own gap across a third publish.
        present(test("fast-over") ? 7200 : 6000);
        advance(8);
    }
    present(1000);
    if (test("target-remains")) advance(84); // first expired, second still fresh
    if (test("gpu-yield")) { gMockGpuLevel = 5; gMockGpuTemp = 580; }
    if (test("hot-pair")) gMockGpuTemp = 700;
}
static void frames() {
    advance(16);
    firedNs = gNowNs;
    const unsigned cost = test("light") ? 11499 : 15000;
    gaokun_frame_timing(gNowNs - cost * 1000, gNowNs - 500000, gNowNs);
    if (test("light")) {
        assert(!gWoken);
        advance(34); // below the first-frame threshold, wait for the timer
        return;
    }
    assert(gWoken == !beforeArmFrame());
    if (agedSingle()) {
        advance(100);
        if (test("heavy-fresh")) gNowNs -= 1000;
        return;
    }
    advance(8); // identical scheduler delay, with or without a second frame
    if (test("heavy-light") || test("pre-heavy-light") || agedPair()) {
        gaokun_frame_timing(gNowNs - 1000000, gNowNs - 500000, gNowNs);
        // Prove both costs reached the producer before checking the worker vote.
        char rows[6][96]{};
        gaokun_perf_sample(rows);
        assert(!strcmp(rows[1], "FRAME n=2 flushUs=500 copyUs=500 gapUs=8000"));
        assert(!strcmp(rows[2], "COST flushSumUs=15000 copySumUs=1000 inputN=0 nextUs=0"));
        if (agedPair()) {
            // Dispatch can lag the wake. At 100 ms the heavy frame expires;
            // the light frame stays fresh for a further 8 ms.
            advance(test("both-expired") ? 100 : 92);
            if (test("pair-fresh")) gNowNs -= 1000; // 1 us inside the window
        }
    }
}
extern "C" kern_return_t mock_host_statistics(host_t host, host_flavor_t flavor,
                                              host_info_t info, mach_msg_type_number_t *count) {
    ++reads;
    if (quiet == 20 && !firedNs && (test("pre-arm") || beforeArmFrame())) {
        assert(!gWaitArmed);
        // After the worker sampled both producers but before it registered a wait.
        if (beforeArmFrame()) frames();
        else media();
    }
    return originalStats(host, flavor, info, count);
}
wait_result_t assert_wait_timeout(event_t event, int interruptible, uint32_t ms, uint32_t scale) {
    assert(!waitEvent && !gWaitArmed && event && ms && interruptible == THREAD_UNINT);
    if (scale != kMillisecondScale) fail("timeout scale mismatch");
    waitEvent = event;
    waitMs = ms;
    const auto result = originalWait(event, interruptible, ms, scale);
    if (quiet == 20 && !firedNs && test("registered")) {
        media();
        assert(gWoken);
    }
    return result;
}
void thread_wakeup(event_t event) {
    if (gWaitArmed && event != waitEvent) fail("wake event mismatch");
    originalWake(event);
}
void clear_wait(thread_t thread, wait_result_t result) {
    assert(waitEvent && gWaitArmed && result == THREAD_AWAKENED);
    originalClear(thread, result);
    waitEvent = nullptr;
    gWoken = false;
}

static void checkVotes() {
    if (test("idle-join") && online && gEpssRegs[0x1324 / 4] != gear())
        fail("stale offline vote");
    for (unsigned i = 0; i < 4; ++i) {
        assert(gEpssRegs[0x2320 / 4 + i] == gear());
        // A distinct valid firmware vote detects even an accidental G0 write.
        assert(gEpssRegs[0x1320 / 4 + i] == (i == 1 && !online ? 2u : gear()));
    }
}
struct Response { unsigned gear, delayUs, wakes; };
static Response expectedResponse() {
    if (test("target-light") || test("gpu-yield")) return {3, 8000, 1};
    if (test("hot-pair")) return {2, 8000, 1};
    if (test("target-remains")) return {3, 100000, 1};
    if (test("over-target-light") || test("fast-over")) return {4, 16000, 1};
    if (test("consume-once")) return {4, 8000, 1};
    if (beforeArmFrame()) return {4, 8000, 0};
    if (test("heavy") || test("heavy-light")) return {4, 8000, 1};
    if (test("light")) return {1, 34000, 0};
    if (test("heavy-fresh") || test("pair-fresh")) return {4, 99999, 1};
    if (test("heavy-expired")) return {0, 100000, 1};
    if (test("pair-expired")) return {1, 100000, 1};
    if (test("both-expired")) return {0, 108000, 1};
    if (test("expired")) return {0, 1000, 1};
    if (test("pre-arm")) return {4, 0, 0};
    return {4, 0, 1}; // input and active media notifications
}
static void drive(unsigned ms, bool blocked) {
    assert(++gStep < 300 && blocked == gWaitArmed);
    syncObservedFromVotes();
    checkVotes();
    if (firedNs) {
        const unsigned elapsedUs = unsigned((gNowNs - firedNs) / 1000);
        if (test("consume-once") && elapsedUs == 28000) {
            assert(!blocked && ms == 20 && gWakeupCount == 1 && gear() == 4);
            puts("PASS consume-once: two calm frames did not replay an old overrun");
            throw StopWorker{};
        }
        if (beforeArmFrame() && elapsedUs == 8000 && !gear() && blocked) {
            // The wait recheck missed the peak. Observe the next real poll.
            assert(ms == 50 && !gWoken);
            advance(ms);
            return;
        }
        const auto expected = expectedResponse();
        assert(gWakeupCount == expected.wakes);
        if (gear() != expected.gear || gNowNs - firedNs != uint64_t(expected.delayUs) * 1000) {
            fprintf(stderr, "FAIL %s: wakes=%u got G%u at %uus, expected G%u at %uus\n",
                    scenario, gWakeupCount, gear(), elapsedUs, expected.gear, expected.delayUs);
            exit(1);
        }
        assert(ms == (expected.gear == 0 ? 50u : 20u));
        assert(blocked == (expected.gear < 4));
        if (test("consume-once")) {
            for (unsigned i = 0; i < 2; ++i) {
                advance(10);
                gaokun_frame_timing(gNowNs - 1000000, gNowNs - 500000, gNowNs);
            }
            return;
        }
        printf("PASS %s: wakes=%u delay=%uus G%u\n", scenario, gWakeupCount, elapsedUs, gear());
        throw StopWorker{};
    }
    if (!quiet && gear()) { advance(ms); return; } // leave the initial boost
    assert(blocked && ms == 50 && !gear() && !gWakeupCount);
    if (!quiet) {
        startNs = gNowNs;
        startReads = reads;
        startArms = gWaitArmCount;
    }
    if (quiet < 20) {
        ++quiet;
        if (quiet == 20 && test("idle-join")) {
            // No input or tier transition to mask a missing same-tier revote.
            advance(7);
            online = true;
            advance(ms - 7);
        } else advance(ms);
        return;
    }
    assert(gNowNs - startNs == 1000000000 && reads - startReads == 20);
    assert(gWaitArmCount - startArms == 20);
    if (test("idle7") || test("idle8") || test("blank")) {
        assert(probes == (online ? 1u : unsigned(gStep)));
        printf("PASS %s: 1000ms G0, 20 timed waits, 20 CPU reads, 0 wakes\n", scenario);
        throw StopWorker{};
    }
    assert(!test("pre-arm") && !test("registered")); // must not block again
    if (test("input") || test("input7") || test("join") || test("idle-join")) {
        advance(7);
        firedNs = gNowNs;
        if (test("join")) online = true;
        for (unsigned i = 0; i < 8; ++i) gaokun_input_activity();
    } else if (train()) {
        trainFrames();
    } else if (test("heavy") || test("heavy-light") || test("light") || agedPair() || agedSingle()) {
        frames();
        if (test("light")) return;
    } else {
        assert(test("last-ms") || test("expired"));
        advance(49);
        gaokun_perf_notify_media_burst(0);
        assert(!gWoken);
        media();
        if (test("expired")) advance(1);
    }
    assert(gWoken && gWakeupCount == 1);
}
void IOSleep(unsigned ms) { drive(ms, false); }
wait_result_t thread_block(thread_continue_t) {
    assert(waitEvent && gWaitArmed && !gWoken);
    drive(waitMs, true);
    const bool woken = gWoken;
    waitEvent = nullptr;
    gWaitArmed = false;
    gWoken = false;
    return woken ? THREAD_AWAKENED : THREAD_TIMED_OUT;
}
int main(int argc, char **argv) {
    assert(argc == 2);
    scenario = argv[1];
    if (test("admission")) { boot::admission(); return 0; }
    if (test("edge")) { edge::placement(); return 0; }
    initMockHardware();
    gEpssRegs[0x2000 / 4] = 1;
    gEpssRegs[0x1324 / 4] = 2;
    online = !test("idle7") && !test("input7") && !test("join") && !test("idle-join");
    if (test("blank")) gaokun_perf_set_panel_off(true);
    gaokun_perf_start();
    assert(gWorkerFn);
    try { gWorkerFn(gWorkerArg, 0); } catch (const StopWorker &) { return 0; }
    return 1;
}
