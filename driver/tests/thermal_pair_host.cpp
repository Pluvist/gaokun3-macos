// SPDX-License-Identifier: BSD-2-Clause-Patent
// The two production workers share the same virtual time and real wake events.
// Kernel waits transfer control to the deterministic host event scheduler.
#include "GaokunBootArgs.h"
#include "GaokunDcvs.h"
#include "GaokunGpuPerfStats.h"
#include "GaokunEpssPolicy.h"
#include <IOKit/IOLib.h>
#include <mach/mach_time.h>
#include "thermal_pair.inc"
#include <algorithm>
#include <condition_variable>
#include <mutex>
#include <thread>

extern "C" unsigned gaokun_gpuss_temperature(int *);
constexpr int AdrenoHfiSuccess = 0;
#include "GaokunDcvs.inc"

namespace {
using namespace gaokun::dcvs;
bool frameBudget;
constexpr unsigned drag = 3200100, idle = drag + 2000000, burst = idle + 220013;
constexpr unsigned lid = burst + 163000, endUs = lid + 900000;
struct Slot {
    thread_continue_t fn;
    void *arg;
    event_t event;
    unsigned due;
    bool woke, stop;
} cpu{}, gpu{};
thread_local Slot *self;
std::mutex lock;
std::condition_variable baton;
Slot *owner;
struct Done {};
unsigned now, user, idleTicks, frame, inputs, cpuChanges, votes, cpuPolls, offPolls;
unsigned badAt, anchor, firstCap, firstFloor, firstBurst, firstIdle, lastVote;
unsigned cpuGear, early, atAnchor, overCap, steadyVotes, missedReads;
uint64_t cycles, busyTicks, pending;
gaokun::perfstats::Tracker util;
gaokun::perfstats::Snapshot published;
unsigned observed, publications;
bool missing, rebase, standby, unknown, falling, frozen;
uint32_t gpuTsens[0x4000 / 4];
bool recovery, delayed, regained, retained;
enum ResumeCase { None, Paired, Unpaired, Lost, Released, Partial, Below } wakeCase;
constexpr unsigned readFault = 3000000, spike = 3300000, coolAt = spike + 100000;
unsigned touchAt, xoPercent;
const char *tag;
constexpr unsigned resumeAt = 3677123, anchorAt = resumeAt + 50000 + 50000 + 200000;

void yieldWorker() {
    std::unique_lock<std::mutex> guard(lock);
    assert(owner == self);
    owner = nullptr;
    baton.notify_all();
    baton.wait(guard, [] { return owner == self; });
    if (self->stop) throw Done{};
}
void worker(Slot *slot) {
    self = slot;
    {
        std::unique_lock<std::mutex> guard(lock);
        baton.wait(guard, [] { return owner == self; });
    }
    try { self->fn(self->arg, 0); assert(false); } catch (const Done &) {}
    std::lock_guard<std::mutex> guard(lock);
    owner = nullptr;
    baton.notify_all();
}
void resume(Slot &s) {
    std::unique_lock<std::mutex> guard(lock);
    owner = &s;
    baton.notify_all();
    baton.wait(guard, [] { return !owner; });
}
unsigned gear() { return gEpssRegs[(0x2000 + 0x320) / 4]; }
unsigned peak() {
    if (touchAt) {
        if (now == spike) return gkepss::kThermCap1Enter;
        if (now > spike && now < coolAt) return gkepss::kThermCap1Enter - 1;
        return cool;
    }
    if (wakeCase && now >= 50000 && now < 250000) {
        if (now == 50000 && wakeCase != Below) return gkepss::kThermCap2Enter;
        if (now == 100000 && wakeCase == Released) return gkepss::kThermCap2Exit;
        return gkepss::kThermCap2Enter - 1;
    }
    if (recovery) {
        if (now < resumeAt || now >= anchorAt + 200000) return cool;
        if (retained && now < anchorAt) return gkepss::kThermCap1Enter;
        const bool high = now >= anchorAt - 5000 && now < anchorAt + 30000;
        return gkepss::kThermCap2Enter - unsigned(!high);
    }
    if (now < drag || now >= drag + 1650000) return cool;
    if (badAt && now > badAt) return (unknown || falling) ? cool : hot;
    return hot - 5;
}
void sensors() {
    for (unsigned bank = 1; bank <= 2; ++bank)
        for (unsigned id = 1; id <= 4; ++id)
            gpuTsens[(bank*0x1000 + 0xa0 + 4*id) / 4] = (1u << 21) | peak();
    if (touchAt && now == readFault) gpuTsens[(0x1000 + 0xa4) / 4] = UINT32_MAX;
    if ((wakeCase == Unpaired && !now) || (wakeCase == Partial && now == 50000) ||
        (wakeCase == Lost && now == 100000) ||
        ((regained || retained) && now == resumeAt + 100000) ||
        (missing && badAt && now > badAt && !anchor) ||
        (unknown && !badAt && now >= drag + 900000))
        gpuTsens[(0x1000 + 0xa4) / 4] = 0;
}
void advance(unsigned to) {
    const unsigned dt = to - now, level = st.current;
    assert(to >= now && level >= 1 && level <= 6);
    const uint64_t span = uint64_t(dt) * mhz[level], active = std::min(pending, span);
    cycles += span;
    pending -= active;
    const auto busyUs = (active + mhz[level] - 1) / mhz[level];
    busyTicks += (now + busyUs) * 192 / 10 - uint64_t(now) * 192 / 10;
    now = to;
    sensors();
}
void publish() {
    // Native finger notification followed by a successful GPU submit and
    // an accepted swap. M9 need not use the legacy CPU-copy timing path.
    gaokun_input_activity();
    ++inputs;
    gaokun_dcvs_notify_submit();
    ++native_legacy_swap_accepted_count;
    pending += 3600000;
}
void drive() {
    unsigned tick = 10000, contact = drag;
    bool closed = false, noise = false;
    for (;;) {
        const unsigned next = std::min({cpu.due, gpu.due, tick, contact,
            closed ? UINT32_MAX : lid, noise ? UINT32_MAX : lid + 190000, endUs});
        advance(next);
        if (now == endUs) break;
        if (now == tick) {
            // Eight aggregate ticks every 10 ms. 50% demand during contact.
            const bool work = (now >= drag && now < idle) || (now >= burst && now < lid)
                              || (standby && now >= lid && now < lid + 150000);
            user += work ? 4 : 0;
            idleTicks += work ? 4 : 8;
            tick += 10000;
        }
        if (now == contact) {
            publish();
            ++frame;
            if (frame == 120) contact = burst;
            else if (frame == 130) contact = UINT32_MAX;
            else contact = (frame < 120 ? drag : burst) + (frame % 120)*1000000u/60;
        }
        if (now == lid) {
            closed = true;
            gaokun_perf_set_panel_off(true);
        }
        if (now == lid + 190000) {
            noise = true;
            const auto prior = st.inputStamp;
            gaokun_input_activity();
            assert(prior == st.inputStamp && !cpu.woke && !gpu.woke);
        }
        // At a tie, producers run before DCVS, then EPSS consumes the state.
        if (now == gpu.due) {
            resume(gpu);
            assert(!st.error && st.stage == Running && st.changes == votes);
            assert(gpu.due == now + (st.current == floorLevel ? 50000 : 36000));
            if (badAt && now > badAt && !anchor) {
                anchor = now;
                assert(anchor == badAt + 50000 && st.current == floorLevel);
                const unsigned bound = gaokun_dcvs_thermal_state(nullptr, &atAnchor);
                assert(bound == (unknown ? unsigned(cool) : 0u));
                if (unknown) assert(atAnchor == 0);
                else if (missing || falling) assert(atAnchor == hot - 5);
                else assert(atAnchor == hot);
            }
            unsigned temp;
            gaokun_dcvs_thermal_state(nullptr, &temp);
            if (temp >= unsigned(hot)) assert(st.current == floorLevel);
            if (temp >= unsigned(warmMid)) assert(st.current <= 3);
            if (now >= idle && now < burst && !firstIdle && st.current == floorLevel) firstIdle = now;
            if (now >= burst && !firstBurst && st.current > floorLevel) firstBurst = now;
        }
        if (now == cpu.due) {
            syncObservedFromVotes();
            resume(cpu);
            ++cpuPolls;
            const unsigned cur = gear();
            assert(cpu.due == now + (closed || !cur ? 50000 : 20000));
            if (cur != cpuGear) ++cpuChanges;
            cpuGear = cur;
            if (now >= drag + 500000 && now < drag + 800000) assert(cur == 4);
            if (anchor && (falling || unknown) && now < anchor + 50000) assert(cur == 4);
            if (anchor && !falling && !unknown && now >= anchor && now < drag + 1550000) {
                if (cur <= 3 && !firstCap) firstCap = now;
                if (cur > 3) ++overCap;
                unsigned temp;
                gaokun_dcvs_thermal_state(nullptr, &temp);
                if (temp >= unsigned(hot)) assert(cur <= 3);
            }
            if (closed) {
                ++offPolls;
                assert(cur <= 3);
                if (!cur && !firstFloor) firstFloor = now;
                if (standby && now >= lid + 50000 && now < lid + 150000) assert(cur == 3);
            }
        }
    }
}

// Let the blanked CPU worker miss one dispatch. DCVS observes the peak
// and then another sample before the CPU handles unblank. Diagnostic reads
// between them must not consume the peak on the governor's behalf.
int resumeWindow(const char *name) {
    gaokun_perf_set_panel_off(true);
    unsigned above = 0, polls = 0, first = 0;
    const bool hold = wakeCase == Paired || wakeCase == Unpaired || wakeCase == Lost;
    while (now < 260000) {
        advance(std::min(cpu.due, gpu.due));
        idleTicks = (now / 10000) * 8;
        if (now == 100000) gaokun_perf_set_panel_off(false);
        if (now == gpu.due) {
            resume(gpu);
            assert(st.stage == Running && !st.error && !votes && st.current == floorLevel);
            unsigned temp = 0;
            const unsigned bound = gaokun_dcvs_thermal_state(nullptr, &temp);
            if (now == 50000) {
                assert(bound == (wakeCase == Unpaired ? peak() : 0u));
                assert(temp == (wakeCase == Unpaired || wakeCase == Partial ? 0u : peak()));
            }
            if (now == 100000) assert(!bound && temp == (wakeCase == Lost ? 0u : peak()));
        }
        if (now != cpu.due) continue;
        syncObservedFromVotes();
        resume(cpu);
        if (!now) {
            assert(!gear() && cpu.due == 50000);
            cpu.due += 50000;
        } else if (now < 250000) {
            if (!polls++) first = gear();
            assert(gear() >= gkepss::kBalancedGear);
            if (gear() > gkepss::kBalancedGear) ++above;
            if (!hold) assert(gear() == gkepss::kNormalGear);
        }
    }
    assert(polls == 8 && now == 260000 && gear() == gkepss::kForegroundGear);
    printf("pair     %-16s first=G%u above_G2=%u/%u cool=G%u votes=%u\n",
           name, first, above, polls, gear(), votes);
    return hold && above ? 43 : 0;
}

// Offset XO against the worker clock, lose a counter and a TSENS register,
// then miss the 73 C peak during idle. Touch on either side of cooling.
// Measure actual first EPSS and HFI votes, not just notification delivery.
int mixedTrace(const char *name) {
    constexpr unsigned late = coolAt - 15000;
    unsigned contact = touchAt, cpuAt = 0, gpuAt = 0, above = 0, firstGear = 0, firstG4 = 0;
    bool lostCpu = false, recoveredCpu = false;
    // The last of eight touches may arrive 93 ms after coolAt. Allow the
    // 350 ms frame hold plus one active poll for the final floor vote.
    const auto lastInput = touchAt + 7u * 1000000u / 120u;
    const auto deadline = frameBudget ? lastInput + kFrameIdleUs + 36000 : coolAt + 450000u;
    while (now < deadline) {
        advance(std::min({cpu.due, gpu.due, contact}));
        idleTicks = (now / 10000) * 8;
        if (now == contact) {
            if (!inputs) assert(!gear() && st.current == floorLevel && !votes);
            publish();
            contact = inputs == 8 ? UINT32_MAX : touchAt + inputs * 1000000 / 120;
        }
        if (now == gpu.due) {
            resume(gpu);
            assert(!st.error && st.stage == Running && st.changes == votes);
            if (now == readFault) assert(st.cooling && st.invalidReason == 1);
            if (now == spike || now == spike + 50000) {
                unsigned temp = 0;
                assert(!gaokun_dcvs_thermal_state(nullptr, &temp) && temp == peak());
                assert(st.cooling && st.current == floorLevel);
            }
            if (now < coolAt) assert(!votes);
            if (!gpuAt && votes) gpuAt = now;
        }
        if (now == cpu.due) {
            syncObservedFromVotes();
            // Fail one CPU TSENS register after the burst, while its
            // input hold is still active. A fresh read must recover it.
            const bool fail = !lostCpu && now >= touchAt + 65000;
            const unsigned saved = gTsensRegs[0xa4 / 4];
            if (fail) gTsensRegs[0xa4 / 4] = UINT32_MAX;
            resume(cpu);
            gTsensRegs[0xa4 / 4] = saved;
            if (now < spike && cpu.due >= spike) cpu.due = late;
            if (now == late) assert(!gear() && cpu.due == late + 50000);
            if (now < coolAt && now >= late && gear() > gkepss::kLightGear) ++above;
            if (now >= touchAt && !cpuAt && gear()) {
                cpuAt = now;
                firstGear = gear();
            }
            if (now >= touchAt && !firstG4 && gear() == gkepss::kForegroundGear) firstG4 = now;
            if (fail) {
                assert(!gear());
                lostCpu = true;
            } else if (lostCpu && !recoveredCpu) {
                assert(gear() == gkepss::kForegroundGear);
                recoveredCpu = true;
            }
        }
    }
    assert(inputs == 8 && st.bad == 1 && missedReads == 1 && recoveredCpu);
    assert(!pending && st.current == floorLevel && cpuAt && gpuAt);
    const unsigned eligible = std::max(touchAt, coolAt);
    assert(gpuAt >= eligible && cpuAt >= touchAt && firstG4 >= eligible);
    printf("pair     %-16s XO=%u%% cpu_us=%u first=G%u G4_us=%u gpu_us=%u above_G1=%u votes=%u\n",
           name, xoPercent, cpuAt - touchAt, firstGear, firstG4 - eligible, gpuAt - eligible, above, votes);
    // A hot first touch starts the 20 ms active cadence 14 ms before
    // cooling. The first eligible CPU poll is therefore 6 ms later.
    const unsigned expectedG4 = touchAt < coolAt ? touchAt + 20000 : touchAt;
    if (cpuAt != touchAt || gpuAt != eligible || firstG4 != expectedG4) return 44;
    if (above) return 43;
    assert(firstGear == (touchAt < coolAt ? gkepss::kLightGear : gkepss::kForegroundGear));
    return 0;
}

// An independent cold boot. One touch after idle causes three bad counter
// reads. The first good anchor contains a one-poll peak at the G2 threshold.
// Later pairs are in the hysteresis band, then cool but idle. No GPU vote
// until GPU work really advances. Finally, a further idle-to-touch wake.
int recoveredWork() {
    const unsigned start = resumeAt, base = anchorAt;
    const unsigned lateSubmit = base + 305000, nextTouch = base + 2000123;
    unsigned event = start, firstG2 = 0, above = 0, hotPolls = 0, recoveredAt = 0;
    unsigned lastGear = 0;
    while (true) {
        const unsigned at = std::min({cpu.due, gpu.due, event});
        if (at > nextTouch + 300000) break;
        advance(at);
        idleTicks = (now / 10000) * 8;
        if (at == start) {
            assert(!gear() && st.current == floorLevel && !st.changes);
            gaokun_input_activity();
            assert(cpu.woke && gpu.woke);
            // Offset the first dispatch, not the governor's subsequent timers.
            if (delayed) cpu.due += 19000;
            event = lateSubmit;
        } else if (at == lateSubmit) {
            assert(!st.recoveries && st.current == floorLevel && !votes);
            pending += 3600000;
            gaokun_dcvs_notify_submit();
            assert(!gpu.woke);
            event = nextTouch;
        } else if (at == nextTouch) {
            assert(!gear() && st.current == floorLevel && st.changes == 2);
            gaokun_input_activity();
            assert(cpu.woke && gpu.woke);
            event = UINT32_MAX;
        }
        if (gpu.due == at) {
            resume(gpu);
            assert(st.stage == Running && !st.error && st.changes == votes);
            if (at >= start && at < base) {
                assert(at == start + (st.bad-1)*50000 && st.bad <= 3);
                assert(gpu.due == at + (st.bad == 3 ? 200000 : 50000));
                assert(st.cooling && st.invalidReason == 4 && st.busy == 101);
            }
            if (at == base) {
                assert(st.bad == 3 && st.current == floorLevel && gpu.due == at + 50000);
                const unsigned bound = gaokun_dcvs_thermal_state(nullptr, &atAnchor);
                assert(bound == ((retained || regained) ? gkepss::kThermCap2Enter : 0u));
                assert(bound ? !atAnchor : atAnchor == gkepss::kThermCap2Enter);
                if (bound) atAnchor = bound;
                assert(st.hottest >= gkepss::kThermCap2Enter);
            }
            if (!recoveredAt && st.recoveries) recoveredAt = at;
            if (at < base + 350000) assert(!st.recoveries && !votes && st.current == floorLevel);
            if (at == base + 350000) assert(st.recoveries == 1 && votes == 1 && st.current > floorLevel);
            if (at == nextTouch) assert(st.current == 2 && votes == 3);
        }
        if (cpu.due == at) {
            syncObservedFromVotes();
            resume(cpu);
            ++cpuPolls;
            if (lastGear != gear()) ++cpuChanges;
            lastGear = gear();
            if (at >= start && at < base)
                assert(gear() == (retained ? gkepss::kLightGear : gkepss::kNormalGear));
            if (retained && at >= base && at < base + 50000)
                assert(gear() == gkepss::kLightGear);
            if (at >= base && at < base + 200000) {
                ++hotPolls;
                if (gear() > gkepss::kBalancedGear) ++above;
                else if (!firstG2) firstG2 = at;
            }
            if (at == nextTouch) assert(gear() == gkepss::kForegroundGear);
        }
    }
    assert(st.bad == 3 && missedReads == 3 && st.recoveries == 1 && recoveredAt == base + 350000);
    assert(votes == 4 && st.current == floorLevel && hotPolls == 10 && !pending);
    printf("%-8s %-8s anchor_dC=%u above_G2=%u/%u requal_us=%u votes=%u cpu=%u/%u\n",
           tag, retained ? "retained" : regained ? "regained" : delayed ? "delayed" : "recovery",
           atAnchor, above, hotPolls,
           recoveredAt-base, votes, cpuChanges, cpuPolls);
    if (above || !firstG2 || firstG2-base > 20000) {
        // Dedicated return code makes a negative control distinguishable
        // from a failed build, an assertion, a sanitizer or a deadlock.
        fprintf(stderr,"FAIL joint cap: %u of %u EPSS polls above G2 after valid 69 C anchor\n",
                above, hotPolls);
        return 42;
    }
    return 0;
}
} // namespace

bool PE_parse_boot_argn(const char *key, void *out, int length) {
    if (!strcmp(key, "gk-dcvs-frame") && length == sizeof(unsigned)) {
        *static_cast<unsigned *>(out) = unsigned(frameBudget);
        return true;
    }
    if (strcmp(key,"gk3") || length != 4) return false;
    *static_cast<unsigned *>(out) = 1;
    return true;
}
void *mock_perf_map(uint64_t pa, uint64_t) {
    if (pa == 0x18590000) return gEpssRegs;
    if (pa == 0x0c263000) return gTsensRegs;
    if (pa == 0x0c250000) return gpuTsens;
    return nullptr;
}
extern "C" int gaokun_cpu8_online() { return 1; }
extern "C" host_t mock_host_self() { return nullptr; }
extern "C" int mock_host_statistics(host_t, host_flavor_t f, host_info_t info, unsigned *count) {
    assert(f == HOST_CPU_LOAD_INFO && *count == HOST_CPU_LOAD_INFO_COUNT);
    if (frozen && now >= lid && now < lid + 500000) return 1;
    auto *c = reinterpret_cast<host_cpu_load_info_data_t *>(info);
    c->cpu_ticks[CPU_STATE_USER] = user;
    c->cpu_ticks[CPU_STATE_IDLE] = idleTicks;
    return KERN_SUCCESS;
}
void mock_perf_published() {}
uint64_t mach_absolute_time() { return (1000000ULL + now)*1000; }
thread_t current_thread() { return self; }
void thread_set_thread_name(thread_t, const char *) {}
void thread_deallocate(thread_t) {}
void thread_terminate(thread_t) { assert(false); }
int kernel_thread_start(thread_continue_t fn, void *arg, thread_t *out) {
    auto &s = arg ? gpu : cpu;
    assert(!s.fn);
    s.fn = fn; s.arg = arg; *out = &s;
    return KERN_SUCCESS;
}
int assert_wait_timeout(event_t ev, int, unsigned ms, unsigned scale) {
    assert(ev && scale == kMillisecondScale);
    self->event = ev; self->due = now + ms*1000;
    return THREAD_WAITING;
}
void clear_wait(thread_t, int) { self->event = nullptr; }
void thread_wakeup(event_t ev) {
    for (auto *slot : {&cpu, &gpu}) {
        if (slot->event != ev) continue;
        if (slot->due > now) ++early;
        slot->due = now;
        slot->woke = true;
    }
}
int thread_block(thread_continue_t) {
    yieldWorker();
    self->event = nullptr;
    const bool woke = self->woke;
    self->woke = false;
    return woke ? THREAD_AWAKENED : THREAD_TIMED_OUT;
}
void IOSleep(unsigned ms) {
    assert(self == &cpu);
    self->due = now + ms*1000;
    yieldWorker();
}
// Keep the real weighted statistics path in this paired worker replay. The
// virtual counter read takes no time, including during a missing sensor read.
void gaokun::publishPerfStats(perfstats::Utilization value, unsigned recoveries,
                              uint64_t timestamp, bool force) {
    assert(self == &gpu && !force && timestamp == mach_absolute_time()/1000);
    assert(value.count || !value.sum);
    const auto prior = util.lastPublishUs;
    const bool valid = util.hasValidUtil;
    ++observed;
    if (util.observe(value, timestamp, 0, 0, recoveries, published)) {
        assert(!publications || timestamp - prior >= perfstats::kPublishIntervalUs ||
               (valid && !published.utilValid));
        assert(published.deviceUtilPct <= 100 && published.recoveryCount == recoveries);
        assert(published.utilValid || !published.deviceUtilPct);
        ++publications;
    }
}
unsigned gaokun::telemetry::readCounters(const Platform &, Counters &c, bool checkCp) {
    assert(checkCp);
    c.xo = mach_absolute_time()/1000*192/10;
    if (touchAt) c.xo = c.xo * xoPercent / 100;
    c.cp = cycles;
    c.busy = busyTicks;
    // The GMU busy counter and XO advance on the same physical edges.
    if (touchAt) c.busy = c.busy * xoPercent / 100;
    if (touchAt && now == readFault) {
        ++missedReads;
        return 1;
    }
    if ((wakeCase == Unpaired && !now) ||
        (recovery && now >= resumeAt && missedReads < 3) ||
        (rebase && !badAt && now >= drag + 900000)) {
        badAt = now;
        ++missedReads;
        return 4; // unstable counter pair, not a GMU access fault
    }
    return 0;
}
int AdrenoHfiExchange(Hfi *, unsigned cmd, const uint32_t *req, unsigned n, unsigned,
                      int (*)(void *), uint32_t *, unsigned, size_t *, uint32_t *) {
    assert(cmd == 30 && n == 3 && req[0] == 1 && !req[2]);
    assert(req[1] && req[1] <= 6 && req[1] != dcvs::st.current);
    assert(now > lastVote);
    lastVote = now;
    ++votes;
    if (now >= drag + 500000 && now < drag + 800000) ++steadyVotes;
    return AdrenoHfiSuccess;
}

int main(int argc, char **argv) {
    assert(argc == 2 || (argc == 3 && !strcmp(argv[2], "--frame")));
    frameBudget = argc == 3;
    tag = "pair";
    if (!strcmp(argv[1], "mixed-hot")) touchAt = coolAt - 14000;
    if (!strcmp(argv[1], "mixed-first")) touchAt = coolAt + 1;
    if (!strcmp(argv[1], "mixed-mid")) touchAt = coolAt + 7000;
    if (!strcmp(argv[1], "mixed-late")) touchAt = coolAt + 34999;
    xoPercent = touchAt == coolAt + 1 || touchAt == coolAt + 34999 ? 101 : 99;
    if (!strcmp(argv[1], "resume-pair")) wakeCase = Paired;
    if (!strcmp(argv[1], "resume-anchor")) wakeCase = Unpaired;
    if (!strcmp(argv[1], "resume-lost")) wakeCase = Lost;
    if (!strcmp(argv[1], "resume-release")) wakeCase = Released;
    if (!strcmp(argv[1], "resume-partial")) wakeCase = Partial;
    if (!strcmp(argv[1], "resume-below")) wakeCase = Below;
    delayed = !strcmp(argv[1], "delayed");
    regained = !strcmp(argv[1], "regained");
    retained = !strcmp(argv[1], "retained");
    recovery = delayed || regained || retained || !strcmp(argv[1], "recovery");
    missing = !strcmp(argv[1], "missing");
    unknown = !strcmp(argv[1], "unknown");
    falling = !strcmp(argv[1], "falling");
    frozen = !strcmp(argv[1], "frozen");
    rebase = unknown || falling || missing || !strcmp(argv[1], "rebase");
    standby = !strcmp(argv[1], "standby");
    initMockHardware();
    gEpssRegs[0x2000/4] = 1;
    sensors();
    gaokun_perf_start();
    unsigned enabled = 0;
    assert(cpu.fn && GK_BOOT_ARG("gk-dcvs", &enabled, sizeof(enabled)) && enabled == 1);
    Device device{};
    device.gmu.hfi.cookie = &device.gmu;
    Platform platform{&device};
    char rows[2][96]{};
    // Three qualified CP pairs, including progress, before running DCVS.
    for (unsigned i = 0; i < 4; ++i) {
        const uint64_t us = 850000 + i*50000;
        telemetry::Counters c{us*192/10, us*mhz[1], i*19200u, 0, 0};
        dcvs::sample(platform, rows, 0, 255, dcvs::cool, c, us);
    }
    assert(gpu.fn && dcvs::st.stage == dcvs::Running);
    std::thread cpuThread(worker,&cpu), gpuThread(worker,&gpu);
    int result = 0;
    if (touchAt) result = mixedTrace(argv[1]);
    else if (wakeCase) result = resumeWindow(argv[1]);
    else if (recovery) result = recoveredWork();
    else drive();
    cpu.stop = gpu.stop = true;
    resume(cpu); resume(gpu);
    cpuThread.join(); gpuThread.join();
    assert(observed == dcvs::st.polls && publications && publications <= observed);
    assert(dcvs::st.frameBudgetOn == unsigned(frameBudget));
    if (recovery || wakeCase || touchAt) return result;
    assert(inputs == 130 && !steadyVotes && early && offPolls && firstFloor);
    assert(firstIdle && firstIdle < burst && firstBurst == burst);
    assert(dcvs::st.current == 1 && !cpuGear && dcvs::st.bad == missedReads);
    if (rebase) assert(anchor && missedReads == 1);
    if (rebase && !unknown && !falling) {
        assert(firstCap);
        if (missing) assert(overCap && firstCap >= anchor + 50000);
        else assert(!overCap && firstCap - anchor <= 20000);
    }
    printf("%-8s %-8s anchor_dC=%u cap_us=%u above=%u idle_us=%u burst_us=%u lid_G0_us=%u "
           "cpu=%u/%u gpu=%u/%u early=%u\n", "pair", argv[1], atAnchor, firstCap ? firstCap-anchor : 0,
           overCap, firstIdle-idle, firstBurst-burst, firstFloor-lid,
           cpuChanges, cpuPolls, votes, dcvs::st.polls, early);
}
