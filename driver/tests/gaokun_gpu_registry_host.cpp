// SPDX-License-Identifier: BSD-2-Clause-Patent
// Hosted IORegistry boundary. Count operations, not simulated wall-clock cost.
static bool failRead;
#include "eco_stubs.inc"
#include "GaokunGpuIfpc.h"
#include <string.h>

static struct Counts {
    unsigned pool, ifpc, dictionaries, numbers, writes, freedDicts, freedNumbers;
} calls;
static volatile uint32_t native_adreno_pool_stats[8];
static ifpc::BurstLeaseStats lease;
static void gaokun_ifpc_stats(ifpc::BurstLeaseStats *out) {
    ++calls.ifpc;
    *out = lease;
}
struct NativeAdrenoMemory {
    static uint64_t poolBytes() { ++calls.pool; return 6ULL << 30; }
};
struct OSNumber {
    uint64_t value;
    unsigned bits;
    static OSNumber *withNumber(uint64_t value, unsigned bits) {
        ++calls.numbers;
        return new OSNumber{value, bits};
    }
    void release() { ++calls.freedNumbers; delete this; }
};
struct OSDictionary {
    struct Entry { const char *key; OSNumber number; } entries[12];
    unsigned size, capacity;
    static OSDictionary *withCapacity(unsigned n) {
        ++calls.dictionaries;
        assert(n == (lease.sets ? 12u : 4u));
        return new OSDictionary{{}, 0, n};
    }
    void setObject(const char *key, OSNumber *n) {
        assert(size < capacity && size < 12);
        entries[size++] = {key, *n};
    }
    void check(const char *key, uint64_t value, unsigned bits = 32) const {
        for (unsigned i = 0; i < size; ++i) {
            const auto &e = entries[i];
            if (!strcmp(e.key, key)) {
                if (e.number.value != value || e.number.bits != bits)
                    fprintf(stderr, "t=%u us %s: got %llu/%u bits, expected %llu/%u bits\n",
                            sim.now, key, (unsigned long long)e.number.value, e.number.bits,
                            (unsigned long long)value, bits);
                assert(e.number.value == value && e.number.bits == bits);
                return;
            }
        }
        assert(false && "missing AGX statistic");
    }
    void release() { ++calls.freedDicts; delete this; }
};
struct IOService {
    OSDictionary last;
    void setProperty(const char *name, OSDictionary *dict) {
        assert(!strcmp(name, "PerformanceStatistics"));
        ++calls.writes;
        last = *dict;
    }
} service;
namespace gaokun {
#include "publisher.inc"
}

static void checkWrite(unsigned expected, int pct, unsigned recoveries = 0) {
    assert(calls.writes == expected && calls.dictionaries == expected && calls.ifpc == expected);
    assert(calls.freedDicts == expected && calls.freedNumbers == calls.numbers);
    const auto &d = service.last;
    assert(d.size == 3u + (pct >= 0) + (lease.sets ? 8 : 0));
    if (pct >= 0) d.check("Device Utilization %", pct);
    const auto used = uint64_t(native_adreno_pool_stats[3]) << 20;
    d.check("In use system memory", used, 64);
    d.check("Alloc system memory", used > (6ULL << 30) ? used : (6ULL << 30), 64);
    d.check("recoveryCount", recoveries);
    if (lease.sets) {
        d.check("GaokunIfpcActive", 1);
        d.check("GaokunIfpcOobHeld", 0);
        d.check("GaokunIfpcSets", 17);
        d.check("GaokunIfpcClears", 16);
        d.check("GaokunIfpcGxOff", 3);
        d.check("GaokunIfpcErrs", 2);
        d.check("GaokunIfpcWaitUsMax", 42);
        d.check("GaokunIfpcWaitUsTotal", 130);
    }
}
static struct Run {
    unsigned bursts, nextFrame, cut, resume, writes, numbers, active, idle, mixed, zeros, full;
    uint64_t stamp, busy;
} runStats;

// M9 floor cadence. Clock 100 ms reads as 49 ms, so both adjacent
// intervals fail validation. Lose the 250 ms read, then anchor at 300 ms.
static void discontinuity() {
    const unsigned t = sim.now;
    assert(++sim.waits <= 12);
    assert(t <= 550000 && sim.delay == 50000);
    const unsigned expected = t == 0 ? 1 : t < 100000 ? 2 : t < 550000 ? 3 : 4;
    checkWrite(expected, t == 50000 ? 100 : t == 550000 ? 17 : -1);
    if (t == 300000) assert(dcvs::st.polls == 5 && calls.pool == 6);
    if (t == 550000) {
        // Only 150..200 and 300..550 are measured. A single 50 ms
        // pulse over those 300 ms rounds to 17%. Exclude both lost spans.
        assert(dcvs::st.bad == 3 && dcvs::st.invalidReason == 4);
        dcvs::put(dcvs::st.stop, 1);
        return;
    }
    failRead = t == 200000;
    sim.cyclesLeft = (t == 0 || t == 200000 || t == 250000 || t == 350000) ?
                     50000ULL * 270 : 0;
    advance(t + sim.delay);
}

// Three consecutive unavailable reads at 150/200/250 ms. The published
// peak must expire on miss three, along with the unpublished 50..100 ms
// peak. Requalifying the counters needs real work after the new anchor.
static void recoveryGap() {
    const auto &s = dcvs::st;
    const unsigned t = sim.now;
    assert(++sim.waits <= 23 && t <= 1250000 && s.current == 1);
    assert(sim.delay == (t == 250000 ? 200000u : 50000u));
    assert(s.recoveries == unsigned(t >= 700000));
    if (t == 700000) assert(s.busy == 0 && sim.busyTicks == 1920000 + 19);
    if (t < 50000) checkWrite(1, -1);
    else if (t < 250000) checkWrite(2, 100);
    else if (t < 750000) checkWrite(3, -1);
    else if (t < 1250000) checkWrite(4, 1, 1);
    else checkWrite(5, 0, 1);
    if (t == 450000) assert(s.polls == 5 && calls.pool == 6 && s.bad == 3);
    if (t == 1250000) {
        assert(s.bad == 3 && s.invalidReason == 4 && !s.changes && calls.numbers == 18);
        dcvs::put(dcvs::st.stop, 1);
        return;
    }
    failRead = t >= 100000 && t < 250000;
    // Four idle pairs after the 450 ms anchor cannot qualify the worker.
    // One microsecond at 270 MHz then supplies nonzero XO ticks. Even
    // though integral policy load is zero, the registry must report 1%.
    sim.cyclesLeft = t < 100000 ? 50000ULL * 270 : t == 650000 ? 270 : 0;
    advance(t + sim.delay);
}

int thread_block(int) {
    if (trace.pattern == Rollback) { discontinuity(); return 0; }
    if (trace.pattern == Gap) { recoveryGap(); return 0; }
    auto &r = runStats;
    const auto &s = dcvs::st;
    assert(++sim.waits < 600 && !s.bad && calls.pool == s.polls + 1);
    if (s.polls) {
        const bool active = s.current > 1;
        assert(sim.delay == (panel.orderedScan ? (active ? 36000u : 50000u)
                                               : (active ? 16000u : 25000u)));
        if (active) ++r.active;
        else ++r.idle;
        if (r.writes == 1 || clockUs() - r.stamp >= 500000) {
            // Independent endpoint oracle. CP MHz and overlapping policy
            // anchors must not change the weight of any elapsed XO tick.
            const auto ticks = clockUs() * 192 / 10 - r.stamp * 192 / 10;
            const auto busy = sim.busyTicks - r.busy;
            assert(busy <= ticks);
            unsigned pct = unsigned((busy * 100 + ticks / 2) / ticks);
            if (busy && !pct) pct = 1;
            checkWrite(++r.writes, pct);
            r.numbers += lease.sets ? 12 : 4;
            if (!pct) ++r.zeros;
            else if (pct == 100) ++r.full;
            else ++r.mixed;
            r.stamp = clockUs();
            r.busy = sim.busyTicks;
        }
    }
    assert(calls.writes == r.writes && calls.ifpc == r.writes &&
           calls.dictionaries == r.writes && calls.numbers == r.numbers);
    native_adreno_pool_stats[3] = 7000 + s.polls;
    sim.woke = false;
    if (s.polls && sim.now >= r.resume) {
        assert(s.current == 1);
        if (r.bursts == 2) { dcvs::put(dcvs::st.stop, 1); return 0; }
        advance(sim.now + 2000);
        gaokun_dcvs_notify_submit();
        assert(sim.woke);
        ++r.bursts;
        r.cut = sim.now + 1150000;
        r.resume = r.cut + 1800000;
        r.nextFrame = sim.now + 8333;
        sim.cyclesLeft = 1ULL << 40;
        return THREAD_AWAKENED;
    }
    const unsigned end = sim.now + sim.delay;
    while (r.nextFrame < r.cut && r.nextFrame <= end) {
        advance(r.nextFrame);
        gaokun_dcvs_observe_fence_complete(8000);
        gaokun_dcvs_notify_submit();
        r.nextFrame += 8333;
        ++sim.frames;
        if (sim.woke) return THREAD_AWAKENED;
    }
    if (sim.now < r.cut && r.cut <= end) {
        advance(r.cut);
        sim.cyclesLeft = 0;
    }
    advance(end);
    return 0;
}

static void replay(bool cp, Pattern pattern = Steady) {
    trace = {};
    trace.pattern = pattern;
    failRead = false;
    sim = {};
    frameBudget = true;
    panel.orderedScan = cp;
    dcvs::st = {};
    dcvs::st.current = dcvs::floorLevel;
    dcvs::st.stage = dcvs::Running;
    calls = {};
    runStats = {};
    perfTracker = {};
    lease = {};
    // Inject optional registry fields only. The worker still has IFPC off.
    if (cp && pattern == Steady) lease = {1, 0, 17, 16, 3, 2, 130, 42, 0, 0};
    native_adreno_pool_stats[3] = 37;
    publishedAcc = nullptr;
    publishPerfStats({}, 0, 0, true);
    assert(!calls.pool && !calls.writes);
    publishedAcc = &service;
    publishPerfStats({}, 0, 0, true);
    checkWrite(1, -1);
    runStats.writes = 1;
    runStats.numbers = lease.sets ? 11 : 3;
    runStats.stamp = clockUs();
    Device device{};
    device.gmu.hfi.cookie = &device.gmu;
    Platform platform{&device};
    dcvs::run(&platform, 0);
    const auto &s = dcvs::st;
    assert(!s.error && s.stage == dcvs::Retired);
    if (pattern == Rollback) {
        assert(sim.now == 550000 && calls.writes == 4);
    } else if (pattern == Gap) {
        assert(sim.now == 1250000 && calls.writes == 5 && s.recoveries == 1);
        printf("M9 recovery misses=%u recoveries=%u writes=%u numbers=%u\n",
               s.bad, s.recoveries, calls.writes, calls.numbers);
    } else {
        const auto &r = runStats;
        assert(s.high == 6 && sim.rises == 2 && s.wakes == 2 && sim.frames > 270);
        assert(r.active && r.idle && r.zeros >= 4 && r.full >= 2 && r.mixed >= 2);
        printf("%s active=%u idle=%u votes=%u writes=%u numbers=%u mixed=%u\n",
               cp ? "M9" : "GMU", r.active, r.idle, s.changes, calls.writes, calls.numbers, r.mixed);
    }
}
int main() {
    replay(false);
    replay(true);
    replay(true, Rollback);
    replay(true, Gap);
    puts("PASS gaokun_gpu_registry_host");
}
