// SPDX-License-Identifier: BSD-2-Clause-Patent
// DISPLAY HOST. Feed a real late rotation into the SPI owner's timing gate.
void activateRate();
void touchLoss(bool finalTry, bool raceRequest);
void repeatLoss();
void runBacklight(unsigned ms);

static unsigned elapsed, readyAt;
bool timingHeld() { return livePanel && livePanel->timingGate; }

static void completeLate() {
    auto &p = *livePanel;
    assert(!timingHeld() && !p.ubwcScan.restores && p.pendingHandle == 7);
    assert(!gaokun_scan_gate(false, false) && !desktop.vm.attempts && !p.job.armed);
    ring.done = 43;
    assert(!gaokun_scan_gate(false, false) && desktop.vm.retired == 1);
    if (badMarker) {
        assert(p.stop == 8 && !p.pendingHandle && !p.job.armed);
        assert(p.lateRetired == 1 && !p.lateResumed);
        return;
    }
    assert(!p.stop && !p.pendingHandle && !p.lateFence && p.job.armed);
    assert(p.lateResumed == 1 && p.lateRetired == 1 && !p.fresh && !p.ubwcScan.posts);
}

void stepWait() {
    assert(++elapsed <= 80);
    tick += 1000;
    if (elapsed == 10 || elapsed == 20 || elapsed == 30 || elapsed == 80)
        std::thread(runBacklight, elapsed).join();
    if (elapsed == readyAt) completeLate();
}

void duringRestore() {
    // On the last permitted acquisition the 80 ms backlight retry falls
    // inside restoreTiming's 25 ms verification, after CTL0 was released.
    assert(!timingHeld());
    if (elapsed == 79) std::thread(runBacklight, 80).join();
}

void startDisplay() {
    static LivePanel p;
    reset(p, Timeout, 0);
    enter(p);
    gaokun_live_drop();
    activateRate();
    assert(gaokun_runtime_hz() == 120);
    hz = 120;
}

void checkBlockedDisplay() {
    auto &p = *livePanel;
    assert(gaokun_runtime_hz() == 120 && p.stop == 8 && !p.job.armed);
    assert(!gaokun_scan_gate(true, false) && !gaokun_scan_gate(false, false));
    assert(!gaokun_live_return(false) && postFrame() == -1);
    assert(!p.fresh && !p.ubwcScan.posts && !p.ubwcScan.restores && p.ubwcScan.active());
    assert(!p.timingGate && !p.lateResumed && desktop.vm.attempts == 1);
}

unsigned recoverDisplay(unsigned completion, bool corrupt) {
    auto &p = *livePanel;
    readyAt = completion;
    p.deferNext = true;
    assert(postFrame() == -1 && p.stop == 5 && p.lateFence == 43);
    assert(!gaokun_live_return(false) && !p.ubwcScan.restores && p.pendingHandle == 7);
    touchLoss(completion == 79, completion != 0);
    assert(elapsed == (completion == 79 ? 79u : 80u));
    badMarker = corrupt;
    if (!completion) completeLate();
    badMarker = false;
    if (corrupt) {
        // A retired mapping alone cannot justify a CPU write or timing change.
        checkBlockedDisplay();
        return elapsed;
    }
    if (completion != 79) {
        assert(gaokun_runtime_hz() == 120);
        repeatLoss();
    }
    assert(gaokun_runtime_hz() == 60);
    hz = 60;
    assert(!p.timingGate && desktop.vm.attempts == 1 && !p.ubwcScan.restores);
    assert(gaokun_scan_gate(true, false) && gaokun_scan_gate(true, true));
    assert(gaokun_live_return(false) && p.ubwcScan.restores == 1 && !p.stopping);
    enter(p);
    assert(postFrame() == 1 && p.fresh == 1 && p.ubwcScan.posts == 1);
    assert(gaokun_live_return(false) && p.ubwcScan.restores == 2);
    livePanel = nullptr;
    return elapsed;
}
// BACKLIGHT HOST
#include "GaokunLidStandby.h"
#include "GaokunBacklightLevels.h"
void startDisplay();
unsigned recoverDisplay(unsigned completion, bool corrupt);
void checkBlockedDisplay();
static size_t darkPackets;
static gaokun_standby::TouchLidGate touch;
using gaokun_standby::TouchAction;

static void advance(unsigned delay) {
    auto *timer = findArmedByDelayMs(delay);
    gNowNs += uint64_t(delay) * NSEC_PER_MSEC;
    assert(timer && timer->fire());
}

static void pairedPackets() {
    assert(gDcsLog.size() == gDcs1.size());
    for (size_t i = 0; i < gDcsLog.size(); ++i) {
        const auto &first = gDcsLog[i], &peer = gDcs1[i];
        assert(first.w0 == peer.w0 && first.w1 == peer.w1 && first.dmaLen == peer.dmaLen);
    }
}

void runBacklight(unsigned ms) {
    const auto delays = gDelayCalls;
    if (!ms) fireAllReady();
    else advance(ms == 80 ? 50 : 10);
    assert(gNowNs == uint64_t(ms) * NSEC_PER_MSEC);
    assert(!denyTryLock && gDelayCalls == delays && gDcsLog.size() == darkPackets);
    assert(gDcs1.size() == darkPackets && !gPanelDbv && !gPanelWrOn);
    assert(gaokun_bl_is_off() && gPerfPanelOffEvents.size() == 1);
}

int main(int argc, char **argv) {
    assert(argc == 2);
    const std::string mode(argv[1]);
    gWithLease = true;
    for (auto &h : gHost) {
        h.regs[0] = 0x20040000U;
        h.regs[1] = 3;
        h.regs[2] = 8;
    }
    gaokun_backlight_probe();
    auto *svc = IOService::gLastRegistered;
    assert(svc && sendBrightness(svc, 1800) == kIOReturnSuccess);
    fireAllReady();
    assert(gPanelDbv == 1800 && gPanelWrOn && !gaokun_bl_is_off());
    assert(touch.step(false) == TouchAction::Pass);
    startDisplay();
    gaokun_backlight_set_lid(true);
    fireAllReady();
    assert(touch.step(true) == TouchAction::Release && touch.step(true) == TouchAction::Drop);
    assert(gaokun_bl_is_off() && gPerfPanelOffEvents.size() == 1 && gPerfPanelOffEvents.back());
    pairedPackets();
    darkPackets = gDcsLog.size();
    gaokun_backlight_set_lid(false);
    assert(touch.step(false) == TouchAction::Pass);
    const auto completion = mode == "last-try" ? 79 : mode == "too-late" ? 80 : 0;
    const auto misses = recoverDisplay(completion, mode == "bad-marker");
    assert(findArmedByDelayMs(100) && touch.step(false) == TouchAction::Pass);
    if (mode == "sleep" || mode == "retarget")
        assert(sendBrightness(svc, mode == "sleep" ? 0 : 2300) == kIOReturnSuccess);
    if (mode == "reclose") {
        gaokun_backlight_set_lid(true);
        assert(touch.step(true) == TouchAction::Release);
    }
    if (mode == "deadline" || mode == "before-deadline")
        gSleepNs += 820ULL * NSEC_PER_MSEC - unsigned(mode == "before-deadline");
    gInjectHardAckFault = mode == "hard-fault";
    gDropDsi1DbvDone = mode == "peer-timeout";
    gSleepOnEnable = mode == "sleep-on-enable";
    const auto delays = gDelayCalls;
    advance(100);
    const bool awake = mode == "wake" || mode == "retarget" || mode == "last-try" ||
                       mode == "too-late" || mode == "before-deadline" || mode == "bad-marker";
    if (gSleepOnEnable) {
        assert(gDcsLog.size() == darkPackets + 1 && !gPanelDbv && gPanelWrOn);
        assert(gaokun_bl_is_off() && gPerfPanelOffEvents.size() == 1);
    } else if (gDropDsi1DbvDone) {
        // DSI0 records the attempted DBV. DSI1 never acknowledged that write.
        assert(gDelayCalls == delays + 1 + 500 && gaokun_bl_is_off());
    } else if (!awake || mode == "retarget") {
        assert(gDcsLog.size() == darkPackets && gDcs1.size() == darkPackets);
    }
    fireAllReady();
    pairedPackets();
    const bool positive = awake || gDropDsi1DbvDone;
    assert(gPanelDbv == (positive ? (mode == "retarget" ? 2300 : 1800) : 0));
    assert(gPanelWrOn == positive && bool(gaokun_bl_is_off()) == !awake);
    assert(gPerfPanelOffEvents.size() == (awake ? 2U : 1U));
    assert(gPerfPanelOffEvents.back() == !awake);
    const bool blankAgain = mode == "sleep" || mode == "reclose";
    const auto packets = gDcsLog.size() - darkPackets;
    assert(packets == (positive ? 2U : gSleepOnEnable ? 3U : unsigned(blankAgain)));
    auto control = [](size_t i, bool on) {
        const auto &pkt = gDcsLog[darkPackets + i];
        assert(pkt.w0 == (on ? 0x80152453U : 0x80150053U) && pkt.dmaLen == 4);
    };
    auto dbv = [](size_t i, unsigned level) {
        const auto &pkt = gDcsLog[darkPackets + i];
        assert(pkt.w0 == 0xC0390003U && pkt.dmaLen == 8 && pkt.w1 == gaokun_bl::payload(level));
    };
    if (blankAgain) dbv(0, 0);
    if (positive) { control(0, true); dbv(1, unsigned(gPanelDbv)); }
    if (gSleepOnEnable) { control(0, true); dbv(1, 0); control(2, false); }
    for (auto *timer : IOTimerEventSource::all) assert(!timer->armed);
    if (gInjectHardAckFault || gDropDsi1DbvDone)
        assert(sendBrightness(svc, 1800) == kIOReturnNotReady);
    if (mode == "bad-marker") {
        assert(touch.step(false) == TouchAction::Pass);
        checkBlockedDisplay();
    }
    printf("PASS %s gate_misses=%u DSI0_DBV=%d PM_off=%u packets_per_host=%zu\n",
           mode.c_str(), misses, gPanelDbv, gaokun_bl_is_off(), packets);
}
