// SPDX-License-Identifier: BSD-2-Clause-Patent
// The ecopanel fixture supplies the existing dual-DSI/INTF geometry and
// counters. Only the real gaokun_scan_gate grants the timing write lease.
#include <cstdio>
#include <thread>
#include "panel_bus.inc"

extern "C" bool gaokun_panel_lease(bool);
extern "C" bool gaokun_panel_adopt(GaokunPanelRate::Report *);
bool timingHeld();
void stepWait();
void duringRestore();
void runBacklight(unsigned);
bool panelLockAvailable();

static Panel panel;
static unsigned notifications, checkedScans, waiterWakes;
static bool openQueued;
static int irqLock;
using IOInterruptState = unsigned;
using IOSimpleLock = int;

static IOInterruptState IOSimpleLockLockDisableInterrupt(IOSimpleLock *lock) {
    assert(lock == &irqLock && timingHeld() && !panel.dpu.critical);
    panel.dpu.critical = true;
    return 1;
}
static void IOSimpleLockUnlockEnableInterrupt(IOSimpleLock *lock, IOInterruptState old) {
    assert(lock == &irqLock && old == 1 && timingHeld() && panel.dpu.critical);
    panel.dpu.critical = false;
}
static void IOLog(const char *, ...) {}
static void IOSleep(unsigned ms) {
    assert(ms == 1 && !timingHeld());
    stepWait();
}
extern uint64_t mach_absolute_time();
static void absolutetime_to_nanoseconds(uint64_t amount, uint64_t *ns) { *ns = amount; }

namespace gaokun {
struct ReadBus {
    Bus *bus = nullptr;
    bool map(unsigned base, unsigned bytes) {
        switch (base) {
        case kMdss0Base:
            bus = &panel.mdss;
            if (openQueued) {
                openQueued = false;
                // The SPI worker has taken the command lock before surveying
                // the panel. The backlight work loop now consumes the lid edge.
                std::thread(runBacklight, 0).join();
            }
            break;
        case kDpu0Base: bus = &panel.dpu; break;
        case kDsi0Base: bus = &panel.master; break;
        case kDsi1Base: bus = &panel.slave; break;
        default: assert(false); return false;
        }
        return bus->map(base, bytes);
    }
    unsigned read(unsigned off) const { assert(bus); return bus->read(off); }
};
}
struct DpuRwBus : gaokun::ReadBus {
    void write(unsigned off, unsigned value) {
        assert(bus && timingHeld());
        bus->write(off, value);
    }
    void delayUs(unsigned us) {
        assert(bus == &panel.dpu);
        panel.dpu.held = timingHeld();
        if (us == 25000) duringRestore();
        bus->delayUs(us);
    }
};

extern "C" void gaokun_touch_wake_waiter() { ++waiterWakes; }
extern "C" void gaokun_display_rate_changed() {
    // Check from another owner: try-lock by the thread holding a mutex
    // would not model a backlight callback.
    std::thread([] { assert(panelLockAvailable()); }).join();
    assert(!timingHeld() && !panel.dpu.critical);
    ++notifications;
}
GaokunTouchStats gTouch{};
#include "session.inc"

static void checkRate(unsigned rate, unsigned code, unsigned epoch) {
    assert(gRuntimeRate.load() == rate && gRuntimeRate.last == code);
    assert(gRuntimeRate.changes() == epoch && notifications == epoch + 1);
    assert(gPanelTiming.armed == (rate == 120) && !timingHeld());
    const unsigned total = rate == 120 ? kVtotal120Hz : kVtotal60Hz;
    for (auto base : {kIntf1Base, kIntf2Base})
        assert(panel.dpu.at(base + kIntfVsyncPerF0Off) == ht * total);
    for (auto *dsi : {&panel.master, &panel.slave})
        assert((dsi->at(kDsiTotalOff) >> 16) + 1 == total);
}

void activateRate() {
    // Use the session readiness check with the eligible panel fixture.
    gTouch.ready = 1;
    gTouch.bus = 3;
    gShortenLock = &irqLock;
    gAdoptPanel = true;
    auto publish = [] {
        const auto get = GaokunTouchStats::get;
#include "enable.inc"
    };
    gTouch.bound = 1;
    gTouch.rawOk = 1;
    publish();
    assert(!gRuntimeRate.load() && !gaokun_request_hz(120) && !waiterWakes);
    gTouch.rawOk = 2;
    publish();
    publish();
    assert(gRuntimeRate.load() == 60 && notifications == 1);
    assert(gaokun_request_hz(120) && waiterWakes == 1);
    gaokun_refresh_idle([](void *) {
        assert(!timingHeld() && !panel.dpu.critical);
        ++checkedScans;
        return true;
    }, nullptr);
    assert(checkedScans == 1 && gE2Status == GaokunPanelRate::Sent && gE2Done == 7);
    checkRate(120, 0, 1);
}

void touchLoss(bool finalTry, bool raceRequest) {
    panel.dpu.lines(kVfpSafeLine);
    const auto writes = panel.writes();
    if (raceRequest) {
        assert(gaokun_request_hz(60) && waiterWakes == 2 && gRuntimeRate.pending());
    }
    openQueued = true;
    assert(gaokun_refresh_lost_touch() == finalTry);
    assert(!openQueued && !gRuntimeRate.pending() && checkedScans == 1);
    if (finalTry) {
        assert(panel.writes() > writes);
        checkRate(60, 4, 2);
    } else {
        assert(panel.writes() == writes);
        checkRate(120, 1, 2);
    }
}
void repeatLoss() {
    // A later loss indication may retry after a gate veto. No second 60 Hz
    // request, panel adoption, or successful touch sample is synthesized.
    assert(gaokun_refresh_lost_touch());
    checkRate(60, 4, 3);
    assert(checkedScans == 1 && gE2Attempts == 1);
}
