// SPDX-License-Identifier: BSD-2-Clause-Patent
// See egate_host.py. Interrupts are delivered through the installed route.
#include <atomic>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <thread>

namespace gaokun {
enum class Step { Translation, Gmu, CpPrepare };
struct ArmSmmu4KIo {
    void *cookie;
    size_t register_bytes;
    int (*read32)(void *,size_t,uint32_t *);
    int (*write32)(void *,size_t,uint32_t);
    int (*barrier)(void *);
};
}
struct IOSimpleLock { std::mutex lock; } irqLock;
thread_local bool holdsPanelLock,inIrq;
IOSimpleLock *IOSimpleLockAlloc() {return &irqLock;}
void IOSimpleLockFree(IOSimpleLock *) {assert(false);}
bool IOSimpleLockLockDisableInterrupt(IOSimpleLock *p) {
    assert(!holdsPanelLock);p->lock.lock();holdsPanelLock=true;return true;
}
void IOSimpleLockUnlockEnableInterrupt(IOSimpleLock *p,bool) {
    assert(holdsPanelLock);holdsPanelLock=false;p->lock.unlock();
}
using event_t=uint32_t *;
enum {THREAD_UNINT,THREAD_WAITING,THREAD_AWAKENED,THREAD_TIMED_OUT,NSEC_PER_USEC=1000};
bool preemption_enabled() {return true;}
bool ml_get_interrupts_enabled() {return !inIrq;}
bool ml_at_interrupt_context() {return inIrq;}
int current_thread() {return 1;}
int assert_wait_timeout(event_t,int,unsigned,unsigned);
int thread_block(void *);
void clear_wait(int,int);
void thread_wakeup(event_t);
#include "GaokunIrq.cpp"

uint32_t gaokun_scan_waiter,gk_display_tick[2];
constexpr int kIOReturnSuccess=0;
bool busy,locked;
unsigned releaseAt,disarmAt,tries,callbacks;
struct Unit {
    bool dead=false,error=false;
    uint32_t done=41;
    bool poisoned() {assert(locked);return dead;}
    uint32_t lastSubmitted() {assert(locked);return 42;}
    int fenceValue(uint32_t *v) {assert(locked);*v=done;return error;}
} ring,submit,vm;
struct {
    Unit *ring,*submit,*vm;
    int lock,published;
} g{&ring,&submit,&vm,0,1};
void IOLockLock(int) {assert(false);}
void IOLockUnlock(int) {assert(locked && !holdsPanelLock);locked=false;}
void releaseGate() {busy=false;gaokun_display_gate_released();}
bool IOLockTryLock(int) {
    assert(!holdsPanelLock && !locked && !inIrq);
    ++tries;
    if(busy) {
        if(tries==releaseAt)releaseGate(); // just after losing the try-lock
        if(tries==disarmAt)native_adreno_disarm_display_watch();
        return false;
    }
    locked=true;
    return true;
}
#include "query.inc"
void gaokun_capture_scan(uint32_t) {assert(false);}
void callback(void *ctx) {assert(holdsPanelLock && ctx==&callbacks);++callbacks;}

using gaokun::Events;
Events events;
constexpr uint32_t flushBit=1u<<20;
uint32_t status=flushBit,fence;
bool failAck;
unsigned masks,acks;
#if !BASELINE
unsigned notedFaults;
extern "C" void gaokun_gpu_note_fault(void) {
    assert(inIrq && events.first && faulted(events));
    ++notedFaults;
}
#endif
int readReg(void *cookie,size_t offset,uint32_t *v) {
    assert(inIrq && offset==(cookie?0x9310u:0x201u)*4);
    *v=cookie?fence:status;
    return 0;
}
int writeReg(void *cookie,size_t offset,uint32_t value) {
    assert(inIrq);
    if(cookie) {assert(offset==0x50c3*4 && value<=1);return 0;}
    assert(offset==0x37*4 && value==status);++acks;
    return failAck;
}
int barrier(void *) {return 0;}
void (*handler)(void *);
void *route;
int attach(uint32_t id,bool edge,void (*fn)(void *),void *ctx,uint32_t *rb,uint64_t *) {
    assert(!edge);
    if(id==gaokun::gicIds[0]) {handler=fn;route=ctx;}
    *rb=2;
    return 0;
}
int mask(uint32_t,bool masked) {assert(masked);++masks;return 0;}
void install() {
    events={};
    events.gpu={nullptr,0x40000,readReg,writeReg,barrier};
    events.gmu={&events,0x26000,readReg,writeReg,barrier};
    events.attach=attach;events.mask=mask;
    assert(!armEvents(events,gaokun::Step::Translation));
    assert(!armEvents(events,gaokun::Step::Gmu));
    assert(!armEvents(events,gaokun::Step::CpPrepare));
}
void burst(unsigned n=1) {
    assert(!inIrq && !holdsPanelLock);
    inIrq=true;
    while(n--)handler(route);
    inIrq=false;
}
void arm() {native_adreno_arm_display_watch(0,0,42,false);}
void checkPanel() {
    native_adreno_register_display_wake(callback,&callbacks);
    // CP completed before registration, so only the dispatch unlock can
    // schedule a recheck before the timer. Race both sides of registration.
    unsigned early=0;
    for(unsigned i=0;i<3;++i) {
        native_adreno_disarm_display_watch();
        const unsigned start=callbacks;
        burst();
        ring.done=42;busy=true;tries=0;releaseAt=i;
        arm();
        if(busy)releaseGate();
        assert(callbacks<=start+1 && tries<=2);
        early+=callbacks-start;
        if(callbacks==start)arm(); // watchdog retries after the missed notification
        assert(callbacks==start+1);
        burst(8);releaseGate();
        assert(callbacks==start+1);
    }
    assert(early==(BASELINE?0u:3u));
    printf("%s unlocks delivered before watchdog=%u/3 ",BASELINE?"bb4eecf":"current",early);
    ring.done=41;tries=releaseAt=0;
    for(unsigned i=0;i<16;++i)arm();
    assert(tries==1);
    releaseGate();
    assert(callbacks==3);
    burst(50);
    assert(callbacks==4);
    busy=true;arm();burst();releaseGate();
    assert(callbacks==5); // completion must still work under contention
    busy=true;arm();native_adreno_disarm_display_watch();releaseGate();burst();
    assert(callbacks==5);
    // Disarm on either try-lock must not resurrect a cancelled watch.
    for(disarmAt=1;disarmAt<=(BASELINE?1u:2u);++disarmAt) {
        busy=true;tries=0;arm();releaseGate();burst();
        assert(callbacks==5 && !watch.armed);
    }
    disarmAt=0;
    // The gate opened just before registration, but the fence is pending.
    // A successful recheck must narrow the watch back to CP-only.
    busy=true;tries=0;releaseAt=1;arm();releaseGate();
    assert(watch.armed==Completion && callbacks==5);
    native_adreno_disarm_display_watch();
    releaseAt=0;
    for(unsigned bad=0;bad<5;++bad) {
        ring.dead=bad==0;vm.dead=bad==1;submit.dead=bad==2;
        ring.error=bad==3;ring.done=bad==4?43:42;
        tries=0;arm();releaseGate();
        assert(tries==1 && callbacks==5);
        native_adreno_disarm_display_watch();
    }
    ring={};submit={};vm={};
    busy=true;arm();native_adreno_register_display_wake(nullptr,nullptr);
    releaseGate();burst();
    assert(callbacks==5);
}

// Pause a real IRQ after publishing its epoch. A new poll sees that same
// epoch, but the IRQ only gets to wake the queue just before registration.
enum Phase {Idle,Published,Registering,Finished};
std::atomic<Phase> phase{Idle};
void waitFor(Phase value) {
    while(phase.load()!=value)std::this_thread::yield();
}
void delayedCallback(void *ctx) {
    callback(ctx);
    phase=Published;
    waitFor(Registering);
}
unsigned wakeCalls,queued,delivered,slice;
enum Mode {Timeout,Storm,Nested,Rearm,DuringRegistration,Delayed} mode;
int assert_wait_timeout(event_t key,int how,unsigned us,unsigned scale) {
    assert(!inIrq && key==&flushEpoch && how==THREAD_UNINT && scale==1000);
    assert(us && us<=1000);
    if(mode==Delayed) {
        phase=Registering;
        waitFor(Finished);
        assert(wakeCalls==1 && !queued && !delivered);
    }
    slice=us;++queued;
    if(mode==DuringRegistration)burst(16);
    return THREAD_WAITING;
}
void thread_wakeup(event_t key) {
    assert(key==&flushEpoch && inIrq);
    ++wakeCalls;delivered=queued;
}
void clear_wait(int,int result) {
    assert(result==THREAD_AWAKENED && queued==1 && delivered==(mode!=Delayed));
    queued=delivered=0;
}
int thread_block(void *) {
    assert(queued && mode!=DuringRegistration);
    assert(BASELINE || mode!=Delayed);
    if(mode==Timeout) {--queued;return THREAD_TIMED_OUT;}
    if((mode==Nested || mode==Rearm) && queued==1) {
        if(mode==Rearm)burst(8);
        assert(gaokun_await_flush(gaokun_flush_epoch(),17));
    } else burst(64);
    assert(delivered && delivered==queued);
    --delivered;--queued;
    return THREAD_AWAKENED;
}
void checkWait() {
    flushEpoch=UINT32_MAX-5;
    const unsigned before=events.completed;
    for(unsigned i=0;i<100;++i) {
        mode=Storm;
        assert(gaokun_await_flush(gaokun_flush_epoch(),5000) && slice==1000);
        assert(!sleeping && !queued);
        burst(16);
    }
    assert(events.completed-before==8000 && gaokun_flush_epoch()==7994);
    printf("active + idle IRQs=8000 wake calls=%u\n",wakeCalls);
    assert(wakeCalls==(BASELINE?6400u:100u));
    mode=Nested;wakeCalls=0;
    assert(gaokun_await_flush(gaokun_flush_epoch(),13) && wakeCalls==(BASELINE?64u:1u));
    mode=Rearm;wakeCalls=0;
    assert(gaokun_await_flush(gaokun_flush_epoch(),13) && wakeCalls==(BASELINE?72u:2u));
    mode=DuringRegistration;wakeCalls=0;
    assert(gaokun_await_flush(gaokun_flush_epoch(),13) && wakeCalls==(BASELINE?16u:1u));
    mode=Timeout;wakeCalls=0;
    assert(gaokun_await_flush(gaokun_flush_epoch(),9) && slice==9);
    burst(64);
    assert(!wakeCalls && !sleeping && !queued);
}
void checkFaults() {
    const auto epoch=gaokun_flush_epoch();
    native_adreno_register_display_wake(callback,&callbacks);
    arm();
    status=0x2000;burst();
    assert(!faulted(events) && gaokun_flush_epoch()==epoch);
#if !BASELINE
    assert(!notedFaults);
#endif
    for(unsigned i=0;i<4;++i) {
        install();
        status=flushBit|(i==0?2u:0u);
        failAck=i==1;fence=i==2;masks=0;
        if(i==3)stopEvents(events);
        burst(3);
        assert(faulted(events) && masks>=3 && !events.completed);
#if !BASELINE
        // The first live fault is counted once per install. A burst after
        // stop merely masks the route and must not count as another fault.
        assert(notedFaults == (i < 3 ? i+1 : 3));
#endif
        assert(gaokun_flush_epoch()==epoch && callbacks==5 && !wakeCalls);
    }
}
void checkConcurrent() {
    status=flushBit;failAck=false;fence=0;
    install();
    native_adreno_register_display_wake(delayedCallback,&callbacks);
    mode=Delayed;wakeCalls=0;flushEpoch=UINT32_MAX;
    arm();
    const auto priorRaces=raceCount;
    std::thread older([] {burst();phase=Finished;});
    waitFor(Published);
    assert(gaokun_flush_epoch()==0);
    assert(gaokun_await_flush(gaokun_flush_epoch(),37));
    older.join();
    assert(!sleeping && !queued && raceCount==priorRaces+!BASELINE);
    mode=Storm;wakeCalls=0;
    assert(gaokun_await_flush(gaokun_flush_epoch(),37) && wakeCalls==(BASELINE?64u:1u));

    // Race the two eligible sources against each other and unregister.
    // Re-register on every cycle, even when the previous callback ran.
    const unsigned first=callbacks;
    watch.arms=UINT32_MAX-1;
    for(unsigned i=0;i<64;++i) {
        native_adreno_register_display_wake(callback,&callbacks);
        const unsigned before=callbacks;
        busy=true;arm();
        std::atomic<bool> start{false};
        std::thread irq([&] {
            while(!start.load())std::this_thread::yield();
            burst(8);
        });
        start=true;
        if(i%2)native_adreno_register_display_wake(nullptr,nullptr);
        releaseGate();
        irq.join();
        assert(callbacks>=before && callbacks<=before+1);
        if(!(i%2))assert(callbacks==before+1);
        native_adreno_register_display_wake(nullptr,nullptr);
        const unsigned retired=callbacks;
        burst();releaseGate();
        assert(!watch.armed && callbacks==retired);
    }
    assert(watch.arms==62 && callbacks>=first+32);
    printf("delayed IRQ re-polls=%u, concurrent registration cycles=64\n",raceCount-priorRaces);
}
void checkRetryFailure() {
    // A failed second query must not leave a gate wake or a coalesced
    // target behind. Recovery still needs a fresh, successful CP read.
    native_adreno_register_display_wake(callback,&callbacks);
    const auto before=callbacks;
    ring.done=42;ring.error=true;tries=0;releaseAt=1;busy=true;
    arm();releaseGate();
    assert(tries==(BASELINE?1u:2u) && callbacks==before && watch.armed==Completion);
    ring.error=false;
    arm();
    assert(callbacks==before+1 && !watch.armed);
    native_adreno_register_display_wake(nullptr,nullptr);
}
int main() {
    install();checkPanel();checkWait();
    assert(acks==events.completed);
    checkFaults();checkConcurrent();checkRetryFailure();
}
