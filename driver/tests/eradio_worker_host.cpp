// SPDX-License-Identifier: BSD-2-Clause-Patent
// Run the production Wi-Fi worker with a monotonic clock and scripted wakeups.
#include "GaokunWifiBoot.h"
#include "GaokunWifiMsi.h"
#include <cassert>
#include <cerrno>
#include <cstdio>
#include <thread>

namespace {
using namespace gaokun_wifi_msi;
constexpr uint64_t ms = 1000000;
enum Work { Busy, LateWork, StickyWake, Mixed, Idle, NoMsi, SlowReport,
            ShortWait, FullWait, AttachFailed, StopDuringWait };
Controller gMsi;
struct {
    Work work;
    uint64_t ns;
    unsigned pumps, yields, waits, clocks, sweeps, reports;
    unsigned binds, starts, masks, disables, wakes;
} sim;

uint64_t nowNs() { ++sim.clocks; return sim.ns; }
[[maybe_unused]] uint64_t nowMs() { return nowNs() / ms; }
bool gaokun_ath_healthy() {
    return sim.pumps < 40 && !(sim.work == StopDuringWait && gMsi.snapshot().state == Quiesced);
}
void deliver() {
    gMsi.handleIrq([] { return true; }, [] { return 0x80000001u; },
                   [](uint32_t v) { assert(v == 0x80000001u); },
                   [] { assert(false); }, [] { assert(false); }, [] {});
}
int msiAttach() {
    assert(gMsi.beginAttach());
    if (sim.work == AttachFailed) {
        assert(!gMsi.finishAttach(-EIO));
        return -EIO;
    }
    assert(gMsi.finishAttach(0));
    if (sim.work != NoMsi) deliver();
    return 0;
}
void msiQuiesce() {
    gMsi.shutdown([] { return true; }, [] { __atomic_add_fetch(&sim.disables, 1u, __ATOMIC_RELAXED); },
                  [] { __atomic_add_fetch(&sim.masks, 1u, __ATOMIC_RELAXED); },
                  [] { __atomic_add_fetch(&sim.wakes, 1u, __ATOMIC_RELAXED); });
}
bool polling() { return sim.work == NoMsi || sim.work == AttachFailed; }
Work work() {
    if (sim.work != Mixed) return sim.work;
    return sim.pumps % 3 == 0 ? Busy : sim.pumps % 3 == 1 ? LateWork : StickyWake;
}
void nw_wifi_irq_mode(int) {}
int nw_wifi_step() {
    ++sim.pumps;
    if (!gMsi.pollIrqMode(sim.ns / ms)) ++sim.sweeps;
    if (sim.pumps == 1 || sim.work == StickyWake) {
        assert(gMsi.takePending() == (polling() ? 0u : 0x80000001u));
    }
    assert(!gMsi.takePending());
    if (work() != Idle && !polling()) sim.ns += work() == FullWait ? ms / 2 : ms / 4;
    return work() == Busy || work() == SlowReport;
}
unsigned nw_wifi_wait_ms(unsigned limit) {
    assert(!polling() && gMsi.live());
    if (sim.work == ShortWait) return 1;
    if (sim.work == FullWait) return 2;
    if (sim.work == StopDuringWait) {
        // Stop races the worker's wait calculation and an in-flight status
        // read. The losing shutdown must not clear, mask or signal again.
        gMsi.handleIrq([] { return true; }, [] {
            std::thread stop(msiQuiesce);
            msiQuiesce();
            stop.join();
            return 4u;
        }, [](uint32_t) { assert(false); }, [] { assert(false); },
           [] { assert(false); }, [] { assert(false); });
        assert(!gMsi.takePending());
    }
    // TX, control or due work may arrive after nw_wifi_step reported idle.
    return work() == LateWork ? 0 : limit;
}
void msiWait(unsigned duration) {
    assert(duration);
    ++sim.waits;
    if (work() == StickyWake) {
        if (sim.work == StickyWake) deliver();
        return; // an already signalled event, no thread_block
    }
    if (sim.work == StopDuringWait) {
        assert(duration == 1 && !gMsi.live());
        return;
    }
    if (sim.work == ShortWait || polling()) assert(duration == 1);
    else if (sim.work == FullWait) assert(duration == 2);
    else assert(duration == kFallbackPollMs);
    sim.ns += duration * ms;
}
void thread_yield_to_preemption() {
    ++sim.yields;
    if (sim.work == SlowReport && sim.yields == 1) assert(sim.pumps == 1);
    if (sim.work != SlowReport) assert(sim.pumps == sim.yields * 8);
}
void gaokun_ath_report(unsigned, int, unsigned, unsigned, unsigned, unsigned, unsigned) {
    ++sim.reports;
    if (sim.work == SlowReport) sim.ns += 2 * ms;
}

// Minimal platform, registration and diagnostics for GaokunAthRun.inc.
constexpr unsigned kMsiSpi = 141, NW_STA_IDLE = 0;
int nw_wifi_bss_count() { return 0; }
int platform, board, gClientLock;
void *gClient;
struct { unsigned stage = 4, scans, bss_seen, frames; int last_err; } nw_wifi_stats;
struct { unsigned peak, used, count, failures; } gMem;
struct nw_wifi_status { unsigned state, tx_rate_100kbps; int signal_dbm; uint8_t mac[6]; };
struct nw_buffer_stats {
    unsigned pool_hits, pool_misses, dma_allocations, dma_frees, allocation_failures, pool_cached_bytes;
};
struct OSString { static OSString *withCString(const char *) { return nullptr; } void release() {} };
struct IOService {
    static IOService *getPlatform() { return nullptr; }
    void setProperty(const char *, OSString *) {}
};
void nw_wifi_set_platform(int *) {}
int serviceStart() { return 0; }
int nw_wifi_start(int *, int *) { return 0; }
void gaokun_ath_fail(int) { assert(false); }
void nw_wifi_buffer_pool_configure(unsigned) {}
bool PE_parse_boot_argn(const char *, unsigned *, size_t) { return false; }
void IOLog(const char *, ...) {}
bool sheng_ethernet_ifnet() { return true; }
void nw_wifi_status_get(nw_wifi_status *) {}
bool gaokun_ath_bind(const uint8_t *) { ++sim.binds; return true; }
void publishAddress(const uint8_t *) {}
void sheng_wifi_net_start(const uint8_t *) { ++sim.starts; }
void IOLockLock(int) {}
void IOLockUnlock(int) {}
void gaokun_wifi_power_ready() { assert(false); }
int nw_wifi_scan(const void *, int) { assert(false); return -1; }
void nw_wifi_buffer_stats_get(nw_buffer_stats *) {}
void nw_wifi_rx_state(char *, int) {}
void run() {
#include "GaokunAthRun.inc"
}
void exercise(Work kind, uint64_t start = 0) {
    sim = {};
    sim.work = kind;
    sim.ns = start;
    gMsi = {};
    if (kind == Idle) gMsi.count = gMsi.fallbackPolls = UINT32_MAX;
    run();
    msiQuiesce(); // repeated stop and a late interrupt must be inert
    deliver();
    assert(sim.binds == 1 && sim.starts == 1);
    const unsigned owned = kind != AttachFailed;
    assert(sim.masks == owned && sim.disables == owned && sim.wakes == owned);
    assert(gMsi.snapshot().state == Quiesced && !gMsi.beginAttach());
    std::printf("work=%u pumps=%u waits=%u yields=%u clock reads=%u sweeps=%u\n",
                unsigned(kind), sim.pumps, sim.waits, sim.yields, sim.clocks, sim.sweeps);
    std::fflush(stdout);
}
} // namespace

int main() {
    exercise(Busy);
    const unsigned busyClocks = sim.clocks;
    assert(sim.yields == 5 && sim.waits == 0);
    exercise(LateWork);
    assert(sim.yields == 5 && sim.waits == 0);
    exercise(StickyWake);
    assert(sim.yields == 5 && sim.waits == 40);
    exercise(Mixed);
    assert(sim.yields == 5);
    exercise(SlowReport);
    assert(sim.yields == 5);
    exercise(Idle);
    assert(!sim.yields && sim.waits == 40 && sim.sweeps == 40 && sim.reports == 4);
    assert(gMsi.snapshot().count == 0 && gMsi.snapshot().fallbackPolls == 38);
    exercise(NoMsi);
    assert(!sim.yields && sim.waits == 40 && sim.sweeps == 40);
    assert(busyClocks <= 48 && sim.clocks <= 83);
    exercise(ShortWait);
    assert(sim.yields == 5 && sim.waits == 40); // only the 250 us of service counts
    exercise(FullWait);
    assert(!sim.yields && sim.waits == 40 && sim.sweeps == 2);
    exercise(AttachFailed);
    assert(!sim.yields && sim.waits == 40 && sim.sweeps == 40);
    exercise(StopDuringWait);
    assert(sim.pumps == 1 && sim.waits == 1 && !sim.yields);
    exercise(Busy, UINT64_MAX - ms + 1); // slice arithmetic across nanosecond wrap
    assert(sim.yields == 5 && !sim.waits);
    std::puts("PASS eradio_worker_host");
}
