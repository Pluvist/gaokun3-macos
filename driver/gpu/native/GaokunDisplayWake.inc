// SPDX-License-Identifier: BSD-2-Clause-Patent
// One physical FIFO, one panel. Like NativeAdrenoSubmit's display watch,
// the notification only schedules the display work loop. It never retires
// the frame. gpuWrote() must re-read the CP timestamp on that work loop.
#include <IOKit/IOLocks.h>
extern "C" {
bool native_adreno_fences_detail(uint32_t *,uint32_t *,uint32_t *);
void native_adreno_register_display_wake(void (*)(void *),void *);
void native_adreno_arm_display_watch(uint32_t,uint32_t,uint32_t,bool);
void native_adreno_disarm_display_watch(void);
unsigned gaokun_display_sample(char (*)[96]);
bool gaokun_display_arm_gate(void);
#if GK3_MAIN
bool gaokun_display_gate_available(void);
void gaokun_display_gate_released(void);
void gaokun_display_rate_changed(void);
extern uint32_t gaokun_scan_waiter;
void gaokun_rotation_wake(uint32_t *);
#endif
bool gaokun_display_watch_ready(void);
extern uint32_t gk_display_tick[2];
}
namespace {
struct DisplayWatch {
    IOSimpleLock *lock;
    void (*wake)(void *);
    void *context;
    uint32_t target;
    unsigned registered,armed,arms,signals,raced,gateArms,gateWakes;
};
DisplayWatch watch{};
enum WaitFor : unsigned { Completion=1, Dispatch=2, Either=Completion|Dispatch };
void signalPanel(bool recheck,WaitFor kind=Completion,uint32_t target=0) {
    if(!(__atomic_load_n(&watch.armed,__ATOMIC_ACQUIRE)&kind))return;
    auto *lock=__atomic_load_n(&watch.lock,__ATOMIC_ACQUIRE);
    if(!lock)return;
    auto irq=IOSimpleLockLockDisableInterrupt(lock);
    unsigned expected=__atomic_load_n(&watch.armed,__ATOMIC_RELAXED);
    if((expected&kind) && watch.wake && (!target || watch.target==target) &&
       __atomic_compare_exchange_n(&watch.armed,&expected,0u,false,
                                   __ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE)) {
        // The registered IOInterruptEventSource queues work and returns.
        // Unregister cannot release its target until this call returns.
        auto *counter=kind==Dispatch?&watch.gateWakes:(recheck?&watch.raced:&watch.signals);
        __atomic_add_fetch(counter,1u,__ATOMIC_RELAXED);
        watch.wake(watch.context);
    }
    IOSimpleLockUnlockEnableInterrupt(lock,irq);
}
bool armPanel(WaitFor kind,uint32_t target=0) {
    if(!gaokun_display_watch_ready())return false;
    auto *lock=__atomic_load_n(&watch.lock,__ATOMIC_ACQUIRE);
    auto irq=IOSimpleLockLockDisableInterrupt(lock);
    // A watchdog tick already queried the CP before asking to re-arm.
    // An uninterrupted watch for that same fence has no check/arm gap.
    // A consumed IRQ, cancellation, new target or gate wait always arms
    // afresh and still performs the original race-closing recheck.
    const bool duplicate=kind==Completion && watch.target==target &&
        __atomic_load_n(&watch.armed,__ATOMIC_ACQUIRE)==Completion;
    const bool arm=watch.wake && !duplicate;
    if(arm) {
        watch.target=target;
        __atomic_add_fetch(kind==Dispatch?&watch.gateArms:&watch.arms,1u,__ATOMIC_RELAXED);
        __atomic_store_n(&watch.armed,unsigned(kind),__ATOMIC_SEQ_CST);
    }
    IOSimpleLockUnlockEnableInterrupt(lock,irq);
    return arm;
}
#if GK3_MAIN
// Only extend a still-live watch. An IRQ or cancellation during the query
// must win, including disarm's lock-free store while we hold watch.lock.
bool changePanelWait(uint32_t target,WaitFor from,WaitFor to) {
    auto *lock=__atomic_load_n(&watch.lock,__ATOMIC_ACQUIRE);
    auto irq=IOSimpleLockLockDisableInterrupt(lock);
    unsigned expected=from;
    const bool changed=watch.target==target &&
        __atomic_compare_exchange_n(&watch.armed,&expected,unsigned(to),false,
                                    __ATOMIC_SEQ_CST,__ATOMIC_ACQUIRE);
    if(changed && to==Either)__atomic_add_fetch(&watch.gateArms,1u,__ATOMIC_RELAXED);
    IOSimpleLockUnlockEnableInterrupt(lock,irq);
    return changed;
}
#endif
}
extern "C" void native_adreno_register_display_wake(void (*callback)(void *),void *ctx) {
    auto *lock=__atomic_load_n(&watch.lock,__ATOMIC_ACQUIRE);
    if(!lock && callback) {
        auto *allocated=IOSimpleLockAlloc();
        if(!allocated)return;
        if(__atomic_compare_exchange_n(&watch.lock,&lock,allocated,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE))lock=allocated;
        else IOSimpleLockFree(allocated);
    }
    if(!lock)return;
    auto irq=IOSimpleLockLockDisableInterrupt(lock);
    __atomic_store_n(&watch.armed,0u,__ATOMIC_RELEASE);
    watch.wake=callback;watch.context=callback?ctx:nullptr;
    __atomic_store_n(&watch.registered,callback?1u:0u,__ATOMIC_RELEASE);
    IOSimpleLockUnlockEnableInterrupt(lock,irq);
}
extern "C" bool gaokun_display_watch_ready(void) {
    return __atomic_load_n(&watch.registered,__ATOMIC_ACQUIRE)!=0;
}
extern "C" void native_adreno_disarm_display_watch(void) {
    __atomic_store_n(&watch.armed,0u,__ATOMIC_RELEASE);
}
extern "C" void native_adreno_arm_display_watch(uint32_t,uint32_t,uint32_t target,bool surface) {
    // This variant uses the global CP timeline only, never a second ring.
    if(!target || surface || !armPanel(Completion,target))return;
    uint32_t issued=0,done=0;
    // Close the window between the first check and arming, outside the
    // IRQ lock. A busy driver gate leaves the bounded timer in place.
#if GK3_MAIN
    uint32_t detail[3]{};
    bool ok=native_adreno_fences_detail(&issued,&done,detail);
    if(!ok && detail[2]==1) {
        // The CP IRQ may have preceded the arm. Accept either a dispatch
        // unlock or a flush exactly once, then try the gate once more in
        // case it opened before publication. Never wait under watch.lock.
        if(!changePanelWait(target,Completion,Either))return;
        ok=native_adreno_fences_detail(&issued,&done,detail);
        if(!ok && detail[2]==1)return;
        if(!changePanelWait(target,Either,Completion))return;
    }
#else
    const bool ok=native_adreno_fences_detail(&issued,&done,nullptr);
#endif
    if(ok) {
        if(int32_t(done-target)>=0)signalPanel(true,Completion,target);
    } else {
        // Invalid samples cannot establish a continuous same-target watch.
        auto *lock=__atomic_load_n(&watch.lock,__ATOMIC_ACQUIRE);
        auto irq=IOSimpleLockLockDisableInterrupt(lock);
        if(watch.target==target)watch.target=0;
        IOSimpleLockUnlockEnableInterrupt(lock,irq);
    }
}
// A failed try-lock has no trusted target yet. Wait for runCore to drop
// the dispatch lock and re-enter gpuWrote(), never fabricate a fence value.
extern "C" bool gaokun_display_arm_gate(void) {
#if GK3_MAIN
    if(!armPanel(Dispatch))return false;
    // The unlock could have preceded the arm. Never take g.lock under watch.lock.
    if(gaokun_display_gate_available())signalPanel(false,Dispatch);
    return true;
#else
    return false;
#endif
}
#if GK3_MAIN
// The panel can finish switching on a completely idle desktop. Schedule
// the same serialized work loop without consuming an armed fence watch.
extern "C" void gaokun_display_rate_changed(void) {
    auto *lock=__atomic_load_n(&watch.lock,__ATOMIC_ACQUIRE);
    if(!lock)return;
    auto irq=IOSimpleLockLockDisableInterrupt(lock);
    if(watch.wake)watch.wake(watch.context);
    IOSimpleLockUnlockEnableInterrupt(lock,irq);
}
extern "C" void gaokun_display_gate_released(void) {
    if(__atomic_load_n(&gaokun_scan_waiter,__ATOMIC_ACQUIRE) &&
       __atomic_exchange_n(&gaokun_scan_waiter,0u,__ATOMIC_SEQ_CST))
        gaokun_rotation_wake(&gaokun_scan_waiter);
    signalPanel(false,Dispatch);
}
#endif
extern "C" unsigned gaokun_display_sample(char (*rows)[96]) {
    if(!gaokun_display_watch_ready())return 0;
    auto value=[](unsigned *v){return __atomic_load_n(v,__ATOMIC_RELAXED);};
    snprintf(rows[0],96,"GPU panelArms=%u panelIRQ=%u panelRace=%u",
        value(&watch.arms),value(&watch.signals),value(&watch.raced));
    snprintf(rows[1],96,"GPU panelGate=%u panelOpen=%u panelWake=%u panelTimer=%u",
        value(&watch.gateArms),value(&watch.gateWakes),value(&gk_display_tick[0]),value(&gk_display_tick[1]));
    return 2;
}
