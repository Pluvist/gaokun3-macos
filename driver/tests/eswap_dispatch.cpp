// SPDX-License-Identifier: BSD-2-Clause-Patent
// Built by eswap_dispatch.py from the patched NativeLegacyDisplay methods.
#include "GaokunSwapDispatch.h"
#include "GaokunPanelMode.h"
#include <cassert>
#include <cstdio>
#include <mutex>
#include <thread>

using namespace gkswap;
constexpr int kIOReturnSuccess=0;
static uint64_t now=1000000;
static unsigned clocks=0;
static uint64_t nowUs() {++clocks;return now;}
struct Family { virtual void kickSwapQueue()=0; };
struct Display : Family {
    uint64_t gk_swap_stats[Count]{1}, lastSubmit=0;
    unsigned loops=0, probes=0, heads=0, arms=0, wakes=0, cancels=0;
    unsigned panels=0, vsync=0, kicks=0;
    unsigned runUs=0;
    bool gated=true, worker=false, valid=true, timerOK=true, reenter=false;
    bool primary=true, logicalPM=true, bootMapping=true, gopFenceIrq=true;
    bool gpuBypass=false, gpuRequest=false, directOn=false, latchRequest=false;
    bool stagedRequest=false, transferred=false, fenceFor=false, fenceWatchArmed=false;
    bool timedKickDeferred=false;
    struct Pin { bool hasDeferredRetire() const {return false;} } snapshotPin;
    Display *fenceTimer=this, *fenceWakeSource=this;
    void syncPanelRate(bool) {++panels;}
    void armVsync() {++vsync;}
    Display *getWorkLoop() {++loops;return this;}
    bool inGate() const {return gated;}
    bool onThread() const {return worker;}
    bool gaokun_perproc_active() {
        ++probes;
        return GaokunPanelMode::perProcSubmitActive(lastSubmit,now);
    }
    bool pendingSwapRequest() {++heads;return valid;}
    bool isValidated(bool head) const {return head;}
    int setTimeoutUS(unsigned us) {assert(us==2000);++arms;return timerOK?0:-1;}
    void interruptOccurred(void *,void *,int) {
        assert(arms==wakes+1 && dispatchSwap.pending);
        ++wakes;
    }
    void cancelTimeout() {++cancels;}
    void kickOnce() {
        ++kicks;
        now+=runUs;
        if(reenter) {reenter=false;kickSwapQueue();}
    }
#include "dispatch.inc"
};

int main() {
    Display d;
    // Concurrent submitters share the same gate. Hold the worker until all
    // requests have arrived so the number of redundant probes is deterministic.
    std::mutex gate;
    std::thread apps[8];
    for(auto &app:apps)app=std::thread([&] {
        for(unsigned i=0;i<128;++i) {
            std::lock_guard<std::mutex> guard(gate);
            d.kickSwapQueue();
        }
    });
    for(auto &app:apps)app.join();
    const auto probes=d.probes, burstClocks=clocks;
    assert(d.loops==probes && d.heads==probes);
    assert(d.panels==1024 && d.vsync==1024 && d.kicks==0);
    assert(d.arms==1 && d.wakes==1 && d.gk_swap_stats[Posted]==1);
    assert(d.gk_swap_stats[Merged]==1023);
    // Desktop exit cannot abandon an already-posted kick or reset its time.
    now+=42;
    d.gk_swap_stats[Enabled]=0;
    d.kickSwapQueue();
    assert(d.gk_swap_stats[Merged]==1024 && d.kicks==0);
    d.reenter=true;
    d.fenceTick(true);
    d.fenceTick(false);
    assert(d.cancels==1 && d.kicks==2 && d.gk_swap_stats[Kicked]==1);
    assert(d.gk_swap_stats[DelayUs]==42 && !d.dispatchSwap.stopped);

    Display policy;
    policy.gated=false;
    policy.kickSwapQueue();
    policy.gated=true;
    policy.worker=true;
    policy.kickSwapQueue();
    policy.worker=false;
    policy.fenceWatchArmed=true;
    policy.kickSwapQueue();
    assert(policy.kicks==3 && !policy.arms && !policy.probes);
    policy.fenceWatchArmed=false;
    policy.kickSwapQueue();
    policy.fenceTick(true);
    assert(policy.kicks==4 && policy.arms==1 && policy.cancels==1);
    assert(!policy.dispatchSwap.pending && !policy.dispatchSwap.running);

    Display active,empty;
    active.lastSubmit=now;
    empty.valid=false;
    clocks=0;
    for(unsigned i=0;i<1024;++i)active.kickSwapQueue();
    const auto busyClocks=clocks;
    clocks=0;
    for(unsigned i=0;i<1024;++i)empty.kickSwapQueue();
    const auto emptyClocks=clocks;
    assert(active.kicks==1024 && empty.kicks==1024 && !active.arms && !empty.arms);
    now+=GaokunPanelMode::kPerProcActiveWindowUs;
    active.kickSwapQueue();
    assert(active.arms==1 && active.wakes==1);
    active.fenceTick(false);
    active.fenceTick(true);
    assert(active.kicks==1025 && !active.cancels && active.dispatchSwap.stopped);
    assert(active.gk_swap_stats[Fallback]==1 && active.gk_swap_stats[Kicked]==1);

    Display failed;
    failed.gk_swap_stats[Fallback]=UINT64_MAX;
    failed.timerOK=false;
    failed.kickSwapQueue();
    failed.kickSwapQueue();
    assert(failed.kicks==2 && failed.arms==1 && !failed.wakes);
    assert(failed.gk_swap_stats[Fallback]==0 && failed.dispatchSwap.stopped);

    // A kick with no transfer completion must not suppress a fresh retry.
    Display retry;
    auto &stats=retry.gk_swap_stats;
    stats[Posted]=stats[Merged]=stats[Kicked]=UINT64_MAX;
    stats[DelayUs]=stats[RunUs]=UINT64_MAX-1;
    retry.runUs=3;
    retry.kickSwapQueue();
    now+=5;
    retry.kickSwapQueue();
    retry.fenceTick(true);
    assert(stats[Posted]==0 && stats[Merged]==0 && stats[Kicked]==0);
    assert(stats[DelayUs]==3 && stats[RunUs]==1 && retry.kicks==1 && !retry.transferred);
    retry.kickSwapQueue();
    assert(retry.wakes==2 && retry.dispatchSwap.pending);
    // The timeout and IRQ callbacks use the same work-loop gate. Either
    // winner drains the token once, even across a desktop policy transition.
    auto service=[&](bool irq) {
        std::lock_guard<std::mutex> guard(gate);
        retry.fenceTick(irq);
    };
    std::thread irq(service,true), timeout(service,false);
    __atomic_store_n(&stats[Enabled],uint64_t(0),__ATOMIC_RELEASE);
    irq.join();
    timeout.join();
    assert(stats[Kicked]==1 && retry.kicks==2 && !retry.dispatchSwap.pending);
    assert(retry.cancels+stats[Fallback]==2 && stats[Fallback]==retry.dispatchSwap.stopped);

    Display revoked;
    revoked.kickSwapQueue();
    revoked.dispatchSwap.cancel();
    revoked.fenceTick(true);
    revoked.fenceTick(false);
    assert(!revoked.kicks && !revoked.cancels && !revoked.dispatchSwap.pending);
    revoked.kickSwapQueue();
    assert(revoked.kicks==1 && revoked.arms==1 && revoked.dispatchSwap.stopped);
    std::printf("burst probes=%u clocks=%u active clocks=%u empty clocks=%u\n",
                probes,burstClocks,busyClocks,emptyClocks);
}
