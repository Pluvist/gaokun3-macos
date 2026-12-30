// SPDX-License-Identifier: BSD-2-Clause-Patent
// Built by present_tune_host.py. The GPU producer is simulated. The scanout,
// lease, display entry points and IRQ watch are production code.
#include <algorithm>
#include <atomic>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <thread>
#include <vector>
#include "../board/gaokun3/display/GaokunDpuUbwcRot.h"
using namespace gaokun;
#include "buses.inc"
#define GK3_MAIN 1

namespace nm::live {
constexpr unsigned width=2560, height=1600, page=16384, pitch=width*8, bgraPitch=width*4;
constexpr unsigned inputBytes=pitch*height, bgraBytes=bgraPitch*height;
using Segment=uint64_t (*)(void *,uint64_t,uint64_t *);
}
int submit();
// Freeze a real poll between gate acquisition and dual-INTF readback.
// The mock wait permits that poll to finish, or simulates a timeout.
std::atomic<bool> inPoll{},canFinish{},notified{};
bool timeout;
unsigned waits;
extern "C" bool gaokun_wait_rotation(uint32_t *word,uint32_t expected,uint32_t left) {
    assert(inPoll && __atomic_load_n(word,__ATOMIC_ACQUIRE)==expected && left<=1000 && left);
    ++waits;
    if(!timeout) {
        canFinish=true;
        while(!notified)std::this_thread::yield();
    }
    return true;
}
extern "C" void gaokun_rotation_wake(uint32_t *);
using Dpu=dpu_ubwc_rot::Scanout<MockMdssBus,MockDpuBus,false>;
struct ObservedScan : Dpu {
    using Dpu::Dpu;
    unsigned polls=0;
    bool collide=false,freeze=false;
    bool poll() {
        ++polls;
        if(freeze) {
            inPoll=true;
            while(!canFinish)std::this_thread::yield();
        }
        if(collide) {
            collide=false;
            assert(submit()==-1); // deterministic arrival while the timer owns the lease
        }
        return Dpu::poll();
    }
};
struct LivePanel {
    MockMdssBus mdss;
    struct Bus : MockDpuBus {
        bool sleepable=true;
        bool mayWait() const {return sleepable;}
    } bus;
    ObservedScan ubwcScan{mdss,bus};
    packed::Scanout<Bus> scan{bus};
    struct {bool armed=true,input8=false; unsigned scanTarget=1;} job;
    bool asyncFlip=true,flipRequested=true,ubwcScanRequested=true,split=true;
    bool ubwcFlagsInit[2]{true,true},ubwcFailed=false,bgraRequested=false;
    unsigned stopping=0,timingGate=0,gateSkips=0,bgraFrames=0;
    unsigned nextSlot=1;
    unsigned lateFence=0;
    bool resumeLate(int &) { assert(false); return false; }
    void cancelScan() {assert(stopping);} // No submit queue in this latch-only fixture.
#include "lease.inc"
    static unsigned get(const unsigned &v) {return __atomic_load_n(&v,__ATOMIC_ACQUIRE);}
    static void bump(unsigned &v) {++v;}
    bool convert(int &,volatile void *,uint64_t,const void *,const uint8_t *,uint32_t,
                 void (*)(void *),void *,bool &,nm::live::Segment,void *) {
        if(!ubwcScan.acquireFlagIova(nextSlot) || !ubwcScan.present(nextSlot,true,asyncFlip))return false;
        nextSlot^=1U;
        return true;
    }
};
int desktop, *published=&desktop;
LivePanel *livePanel;
#include "entry.inc"
int submit() {
    static uint8_t page[16384];
    auto *src=page+((-uintptr_t(page))&16383);
    alignas(8) static uint8_t dst;
    return gaokun_live_present(&dst,6400*2560,6400,src,2560*1600*8,2560*8,src,42,
                               nullptr,nullptr,nullptr,nullptr);
}

void checkScan() {
    LivePanel p;
    livePanel=&p;
    auto &s=p.ubwcScan;
    using namespace dpu_ubwc_rot;
    const SurfaceDesc slots[]={fullUbwcSurface(1,true),fullUbwcSurface(0,true)};
    assert(s.preflight(16,true) && s.enter(slots,2,Orientation::ClockwiseMac));
    auto tick=[] {assert(!gaokun_scan_gate(false,false));};
    for(unsigned i=0;i<240;++i)tick();
    assert(s.polls==(BASELINE?240u:0u));
    std::printf("idle polls=%u ",s.polls);
    s.collide=true;
    tick();
    if(s.collide) { // no timer ownership, present can enter immediately
        s.collide=false;
        assert(submit()==1);
    }
    assert(p.gateSkips==(BASELINE?1u:0u));
    std::printf("idle collisions dropped=%u ",p.gateSkips);
    if(BASELINE)assert(submit()==1);
    assert(s.held() && s.activeSlot()==0 && s.posts==1);
    const auto before=s.polls;
    tick(); // VIG flush still pending
    assert(s.polls==before+1 && s.held() && s.flips==1);
    p.bus.pause();
    using namespace GaokunDpuProbe;
    auto &slave=p.bus.regs[(kIntf2Base+kIntfFrameCntOff)/4];
    --slave;
    tick(); // a single advancing INTF cannot retire the flip
    assert(s.held() && s.flips==1);
    ++slave;
    tick();
    assert(s.polls==before+3 && !s.held() && s.activeSlot()==1 && s.flips==2);
    tick();
    assert(s.polls==before+(BASELINE?4:3));
    assert(submit()==1 && s.held());
    assert(submit()==1 && s.posts==3 && s.flips==3); // presenter may take a posted lease
    assert(gaokun_scan_gate(true,false) && !s.held() && s.flips==4);
    assert(!gaokun_scan_gate(true,false) && !gaokun_live_return(false));
    assert(gaokun_scan_gate(true,true));
    assert(submit()==1 && gaokun_live_return(true));
    assert(!s.active() && !s.held() && s.restores==1 && !p.ubwcFlagsInit[0]);

    LivePanel stuck;
    livePanel=&stuck;
    auto &u=stuck.ubwcScan;
    assert(u.preflight(16,true) && u.enter(slots,2,Orientation::ClockwiseMac));
    assert(submit()==1);
    stuck.bus.advanceFramesOnPause=false;
    const auto start=stuck.bus.us();
    for(unsigned i=0;i<100;++i)tick();
    assert(stuck.bus.us()==start && u.polls==100 && u.held() && u.flips==1);
    assert(!gaokun_live_return(false)); // restore cannot bypass an unconfirmed latch
    assert(u.held() && u.lastError()==Error::LatchTimeout && stuck.bus.us()-start<=50000);
    stuck.bus.advanceFramesOnPause=true;
    for(unsigned i=0;i<18;++i)stuck.bus.pause();
    tick();
    assert(gaokun_live_return(false) && !u.held() && !u.active());
    if(!BASELINE)assert(stuck.ubwcFailed && u.lastError()==Error::LatchTimeout);

    LivePanel stream;
    livePanel=&stream;
    auto &r=stream.ubwcScan;
    assert(r.preflight(16,true) && r.enter(slots,2,Orientation::ClockwiseMac));
    assert(submit()==1);
    for(unsigned mode=0;mode<3;++mode) {
        timeout=mode==1;
        stream.bus.sleepable=mode!=2;
        waits=0;
        inPoll=canFinish=notified=false;
        r.freeze=true;
        stream.bus.pause();
        std::thread timer(tick);
        while(!inPoll)std::this_thread::yield();
        int result=submit();
        canFinish=true;
        timer.join();
        assert(result==((BASELINE || mode!=0)?-1:1));
        assert(waits==(!BASELINE && stream.bus.sleepable?1u:0u));
        stream.bus.sleepable=true;
        if(result<0)assert(submit()==1);
    }
    r.freeze=false;
    for(unsigned i=0;i<120;++i) {
        tick(); // stale notification at the same frame number
        assert(r.held() && r.posts==r.flips);
        if(i%3==0)stream.bus.pause();
        assert(submit()==1); // missed vsync is recoverable through acquire
    }
    assert(gaokun_live_return(true) && r.posts==124 && r.flips==125);
    assert(stream.gateSkips==(BASELINE?3u:2u));
    std::printf("recoverable active drops=%u (timeout and non-sleepable vetoes=2) ",stream.gateSkips-2);
    // Exercise blank/CPU fallback while the session thread owns a poll.
    // Neither timeout nor a non-sleepable caller may steal the posted lease.
    for(unsigned mode=0;mode<3;++mode) {
        LivePanel blank;
        livePanel=&blank;
        auto &scan=blank.ubwcScan;
        assert(scan.preflight(16,true) && scan.enter(slots,2,Orientation::ClockwiseMac));
        assert(submit()==1 && scan.held());
        timeout=mode==1;
        blank.bus.sleepable=mode!=2;
        waits=0;
        inPoll=canFinish=notified=false;
        scan.freeze=true;
        blank.bus.pause();
        std::thread timer(tick);
        while(!inPoll)std::this_thread::yield();
        bool restored=gaokun_live_return(false);
        canFinish=true;
        timer.join();
        assert(restored==(!BASELINE && !mode));
        assert(waits==(!BASELINE && mode!=2?1u:0u));
        assert(scan.restores==unsigned(restored));
        scan.freeze=false;
        blank.bus.sleepable=true;
        if(!restored)assert(gaokun_live_return(false));
        assert(!scan.active() && !scan.held() && scan.restores==1);
    }
    livePanel=nullptr;
}

struct IOSimpleLock {bool held=false;} irqLock;
IOSimpleLock *IOSimpleLockAlloc() {return &irqLock;}
void IOSimpleLockFree(IOSimpleLock *) {assert(false);}
bool IOSimpleLockLockDisableInterrupt(IOSimpleLock *p) {
    assert(!p->held); p->held=true; return true;
}
void IOSimpleLockUnlockEnableInterrupt(IOSimpleLock *p,bool) {
    assert(p->held); p->held=false;
}
#include "wake.inc"
uint32_t gk_display_tick[2],gaokun_scan_waiter;
unsigned queries,wakes,done,captures;
bool irqDuringRead,available,queryBusy;
bool IOLockTryLock(int) {
    assert(!irqLock.held);
    ++queries;
    return !queryBusy;
}
void IOLockLock(int) {assert(false);}
void IOLockUnlock(int) {}
constexpr int kIOReturnSuccess=0;
struct Ring {
    unsigned tail=47;
    bool poisoned() const {return false;}
    unsigned lastSubmitted() const {return tail;}
    int fenceValue(uint32_t *out) {
        if(irqDuringRead)signalPanel(false);
        *out=done;
        return kIOReturnSuccess;
    }
} ring;
struct Driver {
    int published=1,lock=0;
    Ring *ring=&::ring, *submit=&::ring, *vm=&::ring;
} g;
#include "query.inc"
void gaokun_capture_scan(uint32_t target) {assert(target==ring.tail);++captures;}
bool gaokun_display_gate_available() {assert(!irqLock.held);return available;}
void gaokun_rotation_wake(uint32_t *word) {
    assert(livePanel && word==&livePanel->held);
    notified=true;
}
void wake(void *ctx) {assert(irqLock.held && ctx==&wakes);++wakes;}
void checkWatch() {
    auto arm=[](unsigned target) {native_adreno_arm_display_watch(0,0,target,false);};
    native_adreno_register_display_wake(wake,&wakes);
    arm(0);
    native_adreno_arm_display_watch(0,0,42,true);
    assert(!queries);
    for(unsigned i=0;i<8;++i)arm(42);
    assert(!wakes && queries==(BASELINE?8u:1u));
    std::printf("rechecks for 8 same-target arms=%u\n",queries);
    unsigned prior=queries;
    signalPanel(false);
    signalPanel(false);
    assert(wakes==1);
    arm(42);
    arm(43);
    native_adreno_disarm_display_watch();
    arm(43);
    assert(queries==prior+3);
    assert(gaokun_display_arm_gate());
    signalPanel(false);
    assert(wakes==1);
    arm(43);
    assert(queries==prior+4);
    gaokun_display_gate_released();
    assert(wakes==1);
    done=44;
    arm(44); // CP finished between the initial query and registration
    assert(wakes==2);
    irqDuringRead=true;
    arm(44); // racing IRQ already consumed this watch
    assert(wakes==3);
    irqDuringRead=false;
    available=true;
    assert(gaokun_display_arm_gate() && wakes==4);
    arm(45);
    native_adreno_register_display_wake(nullptr,nullptr);
    signalPanel(false);
    arm(45);
    assert(queries==prior+7 && wakes==4);
    native_adreno_register_display_wake(wake,&wakes);
    arm(45);
    assert(queries==prior+8 && wakes==4);
    signalPanel(false);
    assert(wakes==5);
    arm(46);
    gaokun_display_rate_changed();
    assert(wakes==6 && watch.armed==Completion);
    arm(46);
    signalPanel(false);
    assert(wakes==7 && queries==prior+(BASELINE?10:9));
    queryBusy=true;
    arm(47); // failed try-lock. No trustworthy recheck yet.
    queryBusy=false;
    done=47; // completion IRQ coalesced before the gate opened
    arm(47);
    assert(wakes==8 && !watch.armed);

    // Miss the IRQ entirely. The watchdog must still observe actual DMA
    // progress through both the locked query and the publish window.
    for(unsigned fast : {0u,1u}) {
        gk_fast_enabled=fast;
        const unsigned target=++ring.tail;
        unsigned issued=0,retired=0,detail[3]{};
        assert(gaokun_display_query(0,&issued,&retired,detail));
        assert(issued==target && retired==target-1);
        arm(target);
        gaokun_publish_window(true);
        for(unsigned i=0;i<4;++i) {
            assert(gaokun_display_query(target,&issued,&retired,detail) && retired<target);
            arm(target);
        }
        done=target;
        assert(gaokun_display_query(target,&issued,&retired,detail) && retired==target);
        gaokun_publish_window(false);
        native_adreno_disarm_display_watch();
        signalPanel(false); // a stale IRQ cannot manufacture another completion
        assert(captures==fast+1 && wakes==8);
    }
    assert(gk_fast_query[0]==1 && gk_fast_query[1]==4);
}
#if !BASELINE
// The session sampler can win *both* races with blank. A second wait on
// the same post must not grant a new grace period just because an IRQ or
// a timer kept the work loop busy. Exercise the same slot again after wake.
void repeatedBlank(bool reverse) {
    using namespace GaokunDpuProbe;
    using namespace dpu_ubwc_rot;
    LivePanel p;
    livePanel=&p;
    auto &s=p.ubwcScan;
    auto &b=p.bus;
    auto &late=b.regs[((reverse?kIntf1Base:kIntf2Base)+kIntfFrameCntOff)/4];
    const SurfaceDesc slots[]={fullUbwcSurface(1,true),fullUbwcSurface(0,true)};
    timeout=false;
    native_adreno_register_display_wake(wake,&wakes);
    auto poll=[] {assert(!gaokun_scan_gate(false,false));};
    auto race=[&] {
        const auto start=b.us();
        const auto regs=b.regs;
        const unsigned prior=waits,irq=wakes,flips=s.flips;
        inPoll=canFinish=notified=false;
        s.freeze=true;
        std::thread sampler(poll);
        while(!inPoll)std::this_thread::yield();
        // A delayed CP IRQ can consume the current watch, but the new
        // target is still outstanding. Only a real scan can free a page.
        signalPanel(false);
        signalPanel(false);
        unsigned issued=0,retired=0,detail[3]{};
        assert(wakes==irq+1 && gaokun_display_query(ring.tail,&issued,&retired,detail));
        assert(issued==ring.tail && retired==issued-1 && !watch.armed);
        native_adreno_arm_display_watch(0,0,issued,false);
        assert(!gaokun_live_return(false));
        sampler.join();
        s.freeze=false;
        assert(notified && waits==prior+1 && b.us()-start==40000 && b.regs==regs);
        assert(s.active() && s.held() && s.activeSlot()==0 && s.flips==flips);
    };
    auto splitPost=[&] {
        assert(submit()==1 && s.activeSlot()==0);
        b.pause();
        --late;
        b.advanceFramesOnPause=false;
        done=ring.tail++;
        native_adreno_arm_display_watch(0,0,ring.tail,false);
        race();
        assert(p.held==LivePanel::Posted && s.pollPending() && s.lastError()==Error::None);
    };
    for(unsigned generation=0;generation<2;++generation) {
        assert(p.takeLease() && s.preflight(16,true) && s.enter(slots,2,Orientation::ClockwiseMac));
        p.releaseLease();
        p.nextSlot=1;
        for(unsigned i=0;i<126;++i) {
            assert(submit()==1);
            if(i%3==0)poll(); // no new scan
            b.pause();
            if(i%5)poll(); // otherwise the next presenter drains it
        }
        // Retire a previously reposted flip through the next presenter.
        // Even without a restore/enter, slot 1 must get a fresh allowance.
        splitPost();
        ++late;
        b.advanceFramesOnPause=true;
        assert(submit()==1 && s.activeSlot()==1);
        b.pause();
        splitPost();
        assert(s.restores==generation && p.scan.cpu==generation);
        if(generation) {
            for(unsigned i=0;i<32;++i)poll();
            race();
            std::printf("repeated_blank reverse=%u posts=%u held=%u pending=%u err=%u\n",
                        unsigned(reverse),s.posts,unsigned(s.held()),unsigned(s.pollPending()),
                        unsigned(s.lastError()));
            std::fflush(stdout);
            assert(p.held==LivePanel::Idle && !s.pollPending() && s.lastError()==Error::LatchTimeout);
            assert(!p.scanOnline && s.restores==1 && p.scan.cpu==1);
        }
        native_adreno_disarm_display_watch();
        ++late;
        b.advanceFramesOnPause=true;
        poll();
        assert(s.held()==bool(generation) && s.activeSlot()==1-generation);
        assert(gaokun_live_return(false) && !s.active() && !s.held());
        assert(s.restores==generation+1 && p.scan.cpu==generation+1 && p.ubwcFailed==bool(generation));
    }
    assert(!s.preflight(16,true) && s.lastError()==Error::LatchTimeout);
    native_adreno_register_display_wake(nullptr,nullptr);
    livePanel=nullptr;
}
#endif
int main() {
    checkScan();
    checkWatch();
#if !BASELINE
    repeatedBlank(false);
    repeatedBlank(true);
#endif
}
