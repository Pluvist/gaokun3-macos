// SPDX-License-Identifier: BSD-2-Clause-Patent
// Execute the wifi=5 run loop with a virtual clock, the production MSI controller
// and the wait semantics of Ath12kWifi@61c3fac (lx_rt.c, nw_wifi.c).
#include "GaokunWifiBoot.h"
#include "GaokunWifiMsi.h"
#include <cassert>
#include <cerrno>
#include <cstdio>
#include <vector>

namespace {
using namespace gaokun_wifi_msi;
Controller gMsi;
struct {
    uint64_t now, stop, timer, wake;
    bool live, irqMode, ready, failReport, firstIrqAfterPoll, loseIrqBeforeWait;
    unsigned steps, scans;
    bool discover, failScan;
    uint64_t scanStart, nextPump;
    std::vector<unsigned> sleeps;
    std::vector<uint64_t> sweeps;
} sim;

uint64_t nowMs() { return sim.now; }
uint64_t nowNs() { return nowMs() * 1000000; }
bool gaokun_ath_healthy() { return sim.now < sim.stop; }
void deliverIrq() {
    gMsi.handleIrq([]{ return true; }, []{ return 1u; }, [](uint32_t){}, []{}, []{}, []{});
}
int msiAttach() {
    if (!gMsi.beginAttach() || !gMsi.finishAttach(0)) return -1;
    if (sim.live) deliverIrq();
    return 0;
}
void msiQuiesce() { gMsi.beginQuiesce(); }
void nw_wifi_irq_mode(int enabled) { sim.irqMode = enabled; }
int nw_wifi_step() {
    ++sim.steps;
    if (sim.scanStart && !sim.nextPump) sim.nextPump = nowMs();
    assert(sim.steps < 2000);
    nw_wifi_irq_mode(gMsi.pollIrqMode(nowMs()));
    gMsi.takePending();
    if (!sim.irqMode) sim.sweeps.push_back(nowMs());
    if (sim.steps == 1 && sim.firstIrqAfterPoll) deliverIrq();
    if (sim.timer == nowMs()) sim.timer = 0;
    if (sim.steps > 1) sim.ready = false;
    return 0;
}
unsigned nw_wifi_wait_ms(unsigned limit) {
    if (sim.loseIrqBeforeWait) msiQuiesce();
    if (sim.ready) return 0; // control work queued just after nw_wifi_step
    if (sim.timer && sim.timer - nowMs() < limit) limit = unsigned(sim.timer - nowMs());
    // The shim leaves IRQ polling enabled after a full sweep.
    return !sim.irqMode && limit > 1 ? 1 : limit;
}
void msiWait(unsigned ms) {
    sim.sleeps.push_back(ms);
    if (sim.wake && sim.wake - nowMs() < ms) {
        sim.now = sim.wake; // early TX wake, RX vector remains silent
        sim.wake = 0;
        return;
    }
    sim.now += ms;
}

// Unused platform, discovery and diagnostic interfaces in GaokunAthRun.inc.
constexpr unsigned kMsiSpi = 141, NW_STA_IDLE = 0;
int nw_wifi_bss_count() { return 0; }
int platform, board, gClientLock;
void *gClient;
struct { unsigned stage, scans, bss_seen, frames; int last_err; } nw_wifi_stats;
struct { unsigned peak, used, count, failures; } gMem;
struct nw_wifi_status { unsigned state, tx_rate_100kbps; int signal_dbm; uint8_t mac[6]; };
struct nw_buffer_stats {
    unsigned pool_hits, pool_misses, dma_allocations, dma_frees, allocation_failures, pool_cached_bytes;
};
struct OSString {
    static OSString *withCString(const char *) { return nullptr; }
    void release() {}
};
struct IOService {
    static IOService *getPlatform() { return nullptr; }
    void setProperty(const char *, OSString *) {}
};
void nw_wifi_set_platform(int *) {}
int serviceStart() { return 0; }
int nw_wifi_start(int *, int *) { return 0; }
void gaokun_ath_fail(int) { assert(false); }
void nw_wifi_buffer_pool_configure(unsigned) {}
bool PE_parse_boot_argn(const char *name, unsigned *out, size_t) {
    if (!sim.discover || name[0] != 'g' || name[1] != 'w' || name[2]) return false;
    *out = 1;
    return true;
}
void IOLog(const char *, ...) {}
bool sheng_ethernet_ifnet() { return sim.discover; }
void nw_wifi_status_get(nw_wifi_status *) {}
bool gaokun_ath_bind(const uint8_t *) { return sim.discover; }
void publishAddress(const uint8_t *) {}
void sheng_wifi_net_start(const uint8_t *) {}
void IOLockLock(int) {}
void IOLockUnlock(int) {}
void gaokun_wifi_power_ready() {}
int nw_wifi_scan(const void *, int) {
    sim.scanStart = nowMs();
    ++sim.scans;
    return sim.failScan ? -1 : 0;
}
void gaokun_ath_report(unsigned, int, unsigned, unsigned, unsigned, unsigned, unsigned) {
    if (sim.failReport) sim.stop = sim.now; // RDDM or failed execution environment read
}
void nw_wifi_buffer_stats_get(nw_buffer_stats *) {}
void nw_wifi_rx_state(char *, int) {}
void thread_yield_to_preemption() {}

void run() {
#include "GaokunAthRun.inc"
}
void reset(bool live, unsigned duration) {
    gMsi = {};
    sim = {};
    sim.now = 100;
    sim.stop = sim.now + duration;
    sim.live = live;
    nw_wifi_stats.stage = 4;
}
} // namespace

int main() {
    using D = gaokun_wifi_boot::Discovery;
    D d{};
    assert(d.step(0,true,true,false,0,false)==D::None);
    assert(d.step(500,true,true,true,1,false)==D::Ready);
    assert(d.step(4500,true,true,true,1,false)==D::Scan);
    assert(d.step(5000,true,true,false,1,false)==D::None);
    assert(d.step(5500,true,true,true,2,false)==D::None);
    assert(d.step(9499,true,true,true,2,false)==D::None);
    assert(d.step(9500,true,true,true,2,false)==D::Scan);
    assert(d.step(15000,true,true,true,2,false)==D::None && d.done);
    d={};
    assert(d.step(0,true,true,true,0,false)==D::Ready);
    assert(d.step(4000,true,false,true,0,false)==D::None);
    assert(d.step(5000,true,true,true,0,false)==D::Ready);
    assert(d.step(9000,true,true,false,0,false)==D::None);
    assert(d.step(10000,true,true,true,1,true)==D::None && d.done);
    assert(!d.attempts);
    // A menu that issues empty, short scans more frequently than the
    // four-second grace period cannot indefinitely suppress discovery.
    d={};
    assert(d.step(0,true,true,true,0,false)==D::Ready);
    for(unsigned i=1;i<12;++i)assert(d.step(i*1000,true,true,true,i,false)==D::None);
    assert(d.step(12000,true,true,false,12,false)==D::None);
    assert(d.step(12500,true,true,true,12,false)==D::Scan);
    assert(d.step(12600,true,true,true,13,false)==D::None);
    assert(d.step(12700,true,true,true,14,false)==D::None);
    assert(d.step(12800,true,false,true,14,false)==D::None);
    assert(d.step(28000,true,true,true,14,false)==D::Ready);
    assert(d.step(30000,true,true,true,15,false)==D::None);
    assert(d.step(31000,true,true,true,16,true)==D::None && d.done && d.attempts==1);
    d={};
    assert(d.step(1000,true,true,true,20,false)==D::Ready);
    assert(d.step(2000,true,true,true,21,false)==D::None);
    assert(d.step(100,true,true,true,0,false)==D::None);
    assert(d.step(4099,true,true,true,0,false)==D::None);
    assert(d.step(4100,true,true,true,0,false)==D::Scan);
    reset(false, 10);
    run();
    assert(sim.sleeps == std::vector<unsigned>(10, 1)); // no proven MSI
    assert(sim.sweeps.size() == 10);

    reset(true, 1000);
    run();
    std::printf("1 s idle: %zu sleeps, %zu IRQ sweeps\n", sim.sleeps.size(), sim.sweeps.size());
    std::fflush(stdout);
    assert(sim.sweeps.size() == 1000 / kFallbackPollMs);
    assert(sim.sleeps == std::vector<unsigned>(sim.sweeps.size(), kFallbackPollMs));

    reset(true, 100);
    sim.ready = true;
    sim.timer = 107;
    sim.wake = 113;
    run();
    assert(sim.steps == 5); // initial pump, control work, timer, TX, next sweep
    assert((sim.sleeps == std::vector<unsigned>{7, 43, 37, 50}));
    assert((sim.sweeps == std::vector<uint64_t>{100, 150}));

    reset(false, 50);
    sim.firstIrqAfterPoll = true; // no sweep deadline established yet
    run();
    assert(sim.steps == 2 && sim.sleeps == std::vector<unsigned>{50});
    assert((sim.sweeps == std::vector<uint64_t>{100, 100}));

    reset(true, 10);
    sim.loseIrqBeforeWait = true; // quiesced between live() and waitBudget()
    run();
    assert(sim.sleeps == std::vector<unsigned>(10, 1));
    assert(sim.sweeps.size() == 10);

    reset(true, 50);
    sim.failReport = true;
    run();
    assert(sim.sleeps.empty() && gMsi.snapshot().state == Quiesced);

    reset(true, 50);
    nw_wifi_stats.stage = 2; // PCI initialized, radio registration still pending
    run();
    assert((sim.sleeps == std::vector<unsigned>{1, 49}));
    for (bool fail : {false, true}) {
        reset(true, 4600);
        sim.discover = true;
        sim.failScan = fail;
        gClient = &sim;
        run();
        assert(sim.scans == 1 && sim.scanStart == 4100);
        assert(sim.nextPump == sim.scanStart + (fail ? 50 : 0));
        reset(true, 30000);
        sim.discover = true;
        sim.failScan = fail;
        run();
        assert(sim.scans == 2 && sim.scanStart == 8100);
    }
    std::puts("PASS wifi_worker_idle_host");
}
