// SPDX-License-Identifier: BSD-2-Clause-Patent
// Built by ordered_display_host.py. The CP, VM and XNU scheduler are simulated.
#include <algorithm>
#include <atomic>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <vector>
#include "GaokunCache.h"
#include "GaokunDpuUbwcRot.h"
using namespace gaokun;
#include "buses.inc"

using event_t=uint32_t *;
enum { THREAD_UNINT, THREAD_WAITING, THREAD_AWAKENED, THREAD_TIMED_OUT, NSEC_PER_USEC=1000 };
unsigned denied;
bool preemption_enabled(){return denied!=1;}
bool ml_get_interrupts_enabled(){return denied!=2;}
bool ml_at_interrupt_context(){return denied==3;}
int current_thread(){return 1;}
void thread_wakeup(event_t);
void clear_wait(int,int);
int assert_wait_timeout(event_t,int,unsigned,unsigned);
int thread_block(void *);
#include "GaokunWait.inc"

enum Action { Scan, Grant, CancelAtArm, Lost, Join, Timeout, Follow };
Action action;
uint64_t tick,releaseAt;
unsigned hz=60,dropDelay,retakes,blocks,notices,clears,slice;
bool locked,isolated=true,denyGate,badMarker,rendererInvalid;
// Pause a session poll at marker validation or just before lease publication.
bool freezeMarker,freezeRelease,expectRepost;
std::atomic<bool> atMarker{},releaseMarker{};
void pauseSampler() {
    atMarker=true;
    while(!releaseMarker)std::this_thread::yield();
}
std::thread sampler;
event_t queued;
uint32_t gk_display_submit=42;
extern "C" void gaokun_display_gate_released(){assert(!locked);}
extern "C" void gaokun_revoke_coherence(){assert(false);}
bool gaokun_descriptor_isolated(){assert(locked);return isolated;}
enum { NativeAdrenoRingFenceComplete, NativeAdrenoRingFenceTimeout };

namespace nm::live {
constexpr unsigned width=2560, height=1600, page=16384, pitch=width*8, bgraPitch=width*4;
constexpr unsigned inputBytes=pitch*height, bgraBytes=bgraPitch*height;
using Segment=uint64_t (*)(void *,uint64_t,uint64_t *);
}
namespace gaokun {
extern "C" void gaokun_release_scan(uint32_t);
struct NmPort {static uint64_t monotonicUs(){return tick;}};
unsigned gaokun_runtime_hz(){return hz;}
bool gaokun_live_valid(){assert(locked);return !rendererInvalid;}
bool gaokun_live_take(){
    if(locked || denyGate || rendererInvalid)return false;
    locked=true;
    return true;
}
void gaokun_live_drop(){assert(locked);locked=false;tick+=dropDelay;dropDelay=0;}
void gaokun_live_resume(){assert(!locked);locked=true;++retakes;}
struct Events {unsigned stopping=0; bool fatal=false;};
bool faulted(Events &e){return e.fatal;}
struct Platform {Events events;} platform;
struct Ring {
    bool broken=false;
    uint32_t done=42,tail=43,expectedSeq=43;
    uint32_t completedFence(){assert(locked);return done;}
    uint32_t lastSubmitted(){assert(locked);return tail;}
    int fenceValue(uint32_t *value){assert(locked);*value=done;return 0;}
    int wait(uint32_t seq,int *,unsigned,uint32_t *seen) {
        assert(locked && seq==expectedSeq);
        *seen=done;
        if(broken)return -1;
        return seq<=done ? NativeAdrenoRingFenceComplete : NativeAdrenoRingFenceTimeout;
    }
} ring;
struct Desktop {
    struct Vm {
        unsigned retired=0,attempts=0;
        bool fail=false;
        bool handleIsolated(uint64_t h){return h==7;}
        int retireJobAfterCompletion(uint64_t h){
            assert(locked && h==7 && gaokun::ring.done>=gaokun::ring.expectedSeq && !retired);
            ++attempts;
            if(fail)return -1;
            ++retired;
            return 0;
        }
    } vm;
    Ring *ring=&gaokun::ring;
    Platform *platform=&gaokun::platform;
} desktop,*published=&desktop;
struct LivePanel {
    MockMdssBus mdss;
    struct Bus:MockDpuBus {bool mayWait() const {return gaokun_can_await_flush();}} bus;
    dpu_ubwc_rot::Scanout<MockMdssBus,Bus,false> ubwcScan{mdss,bus};
    struct Packed : packed::Scanout<Bus> {
        using packed::Scanout<Bus>::Scanout;
        bool held() const {
            // releaseLease samples this after resumeLate cleared lateFence.
            if(freezeRelease && !atMarker)pauseSampler();
            return packed::Scanout<Bus>::held();
        }
    } scan{bus};
    bool orderedScan=true,asyncFlip=true,flipRequested=true,ubwcScanRequested=true,split=true;
    bool ubwcFlagsInit[2]{true,true},ubwcFailed=false,flow=true,softwareView=false,timed=false;
    unsigned trialState=0,gateSkips=0,bgraFrames=0,fresh=0;
    bool bgraRequested=false,deferNext=false;
    unsigned stopping=0,timingGate=0,scanWaits=0,caughtUp=0,scanMisses=0;
    unsigned aborts=0,expiredBefore=0,expiredSeen=0;
    int clock=0;
    struct {
        bool armed=true,coherent=false,input8=false;
        unsigned seq=43,scanTarget=1;
        bool acquire(bool) {
            assert(!armed && seq==ring.expectedSeq && desktop.vm.retired==1);
            if(freezeMarker)pauseSampler();
            return !badMarker;
        }
    } job;
    gkproof::Recovery recovery;
    gkproof::ScanFence scanFence;
#include "panel.inc"
    bool convert(Desktop &s,volatile void *,uint64_t,const void *,const uint8_t *,uint32_t,
                 void (*)(void *),void *,bool &,nm::live::Segment,void *) {
        if(stop || !job.armed)return false;
        if(deferNext) {
            deferNext=false;
            assert(gaokun_live_take());
            job.armed=false;
            uint64_t relock=0;
            assert(waitOutside(s,7,relock)==5);
            gaokun_live_drop();
            return false;
        }
        assert(!pendingHandle && job.armed && desktop.vm.retired==1);
        ++fresh;
        return ubwcScan.acquireFlagIova(1) && ubwcScan.present(1,true,true);
    }
};
LivePanel *livePanel;
#include "capture.inc"
#include "present.inc"
#include "return.inc"
}
namespace gkcache {
#include "submit.inc"
}

bool paired;
int parkPair();
void registerPair(event_t,unsigned);
void wakePair(event_t);

void reset(LivePanel &p,Action what,unsigned after,unsigned delay=0) {
    assert(!queued && !sleeping && !p.scanFence.active() && !gkcache::handoff.active());
    livePanel=&p;
    action=what;
    tick=100000;
    releaseAt=tick+after;
    dropDelay=delay;
    blocks=notices=clears=retakes=0;
    locked=true;
    ring={};
    desktop.vm={};
}
void thread_wakeup(event_t key) {
    if(paired)return wakePair(key);
#if !BASELINE
    if(expectRepost) {
        assert(freezeRelease && key==queued && key==&livePanel->held && *key==LivePanel::Posted);
        ++notices;
        return;
    }
#endif
    if((freezeMarker || freezeRelease) && !queued) {
        assert(action==Timeout && key==&livePanel->held && !*key);
        ++notices;
        return;
    }
    assert(key==queued && (key==&flushEpoch || !*key));
    ++notices;
}
void clear_wait(int,int) {
    assert(queued && !*queued);
    queued=nullptr;
    ++clears;
}
int assert_wait_timeout(event_t key,int how,unsigned us,unsigned scale) {
    assert(!locked && !queued && how==THREAD_UNINT && scale==1000 && us>0);
    assert(us<=((key==&flushEpoch || BASELINE || hz!=60)?1000u:4000u));
    if(paired) {
        registerPair(key,us);
        return THREAD_WAITING;
    }
    queued=key;
    slice=us;
    if(action==CancelAtArm)gaokun_release_scan(42);
    return THREAD_WAITING;
}
int thread_block(void *) {
    if(paired)return parkPair();
    ++blocks;
    assert(!locked && queued && blocks<=33);
#if !BASELINE
    if((freezeMarker || freezeRelease) && action==Follow) {
        assert(queued==&livePanel->held && *queued==LivePanel::PollWaiter && slice==1000);
        tick+=125;
        releaseMarker=true;
        sampler.join();
        assert(notices==1);
        queued=nullptr;
        return THREAD_AWAKENED;
    }
#endif
    if(action==Timeout || tick+slice<releaseAt) {
        tick+=slice;
        queued=nullptr;
        return THREAD_TIMED_OUT;
    }
    tick=releaseAt;
    if(action==Scan) {
        assert(queued==&livePanel->scanFence.ticket);
        gaokun_release_scan(41);
        assert(!notices && *queued==42);
        gaokun_release_scan(42);
    } else if(action==Grant) {
        assert(queued==&gkcache::handoff.ticket);
        locked=true;
        gkcache::queuedRotation(42,7,gkproof::frameBase);
        locked=false;
    } else {
        assert(queued==&flushEpoch);
        if(action==Join) {
            locked=true;
            gaokun_live_before_unmap(&desktop.vm,8);
            assert(!desktop.vm.retired && livePanel->pendingHandle==7);
            ring.done=43;
            gaokun_live_before_unmap(&desktop.vm,7);
            assert(desktop.vm.retired==1 && !livePanel->pendingHandle);
            locked=false;
        } else if(action==Follow)ring.done=43;
        else assert(action==Lost); // An unrelated IRQ never completes DMA.
        signalFlush();
    }
    queued=nullptr;
    return THREAD_AWAKENED;
}

void enter(LivePanel &p) {
    using namespace dpu_ubwc_rot;
    const SurfaceDesc slots[]={fullUbwcSurface(1,true),fullUbwcSurface(0,true)};
    assert(p.takeLease() && p.ubwcScan.preflight(16,true));
    assert(p.ubwcScan.enter(slots,2,Orientation::ClockwiseMac));
    p.releaseLease();
}
bool capture() {
    gaokun_capture_scan(42);
    const bool ok=livePanel->scanFence.active()==42;
    gaokun_release_scan(42);
    return ok;
}
void reentry() {
    LivePanel p;
    reset(p,Scan,0);
    unsigned admissions=0,readers=0;
    for(unsigned cycle=0;cycle<61;++cycle) {
        assert(!capture());
        enter(p);
        assert(p.takeLease());
        p.job.armed=false;
        p.pendingHandle=7;
        assert(!gkcache::rotationReads(&desktop.vm,8));
        isolated=false;
        assert(!gkcache::rotationReads(&desktop.vm,7) && !capture());
        isolated=true;
        readers+=gkcache::rotationReads(&desktop.vm,7);
        p.pendingHandle=0;
        p.job.armed=true;
        admissions+=capture();
        auto &s=p.ubwcScan;
        assert(s.acquireFlagIova(1) && s.present(1,true,true));
        p.releaseLease();
        p.bus.pause();
        using namespace GaokunDpuProbe;
        auto &slave=p.bus.regs[(kIntf2Base+kIntfFrameCntOff)/4];
        --slave;
        assert(!gaokun_scan_gate(false,false) && s.held() && s.activeSlot()==0);
        ++slave;
        assert(!gaokun_scan_gate(false,false) && !s.held() && s.activeSlot()==1);
        assert(gaokun_live_return(false) && !s.active() && !capture());
    }
    assert(admissions==(BASELINE?1u:61u) && readers==admissions && p.ubwcScan.restores==61);
    std::printf("reentry reservations=%u/60 rotation_readers=%u/60 restores=%u\n",
                admissions-1,readers-1,p.ubwcScan.restores);
    enter(p);
    p.bus.injectVig1UbwcErrOnFlush=1;
    assert(p.takeLease() && p.ubwcScan.present(1,true,true));
    p.releaseLease();
    p.bus.pause();
    assert(!gaokun_scan_gate(false,false) && p.ubwcScan.held() && !capture());
    assert(!p.takeLease(true) && p.ubwcScan.ubwcErrors);
}
void schedule() {
    LivePanel p;
    enter(p);
    for(hz=60;hz<=120;hz+=60)for(auto what:{Scan,Grant}) {
        unsigned total=0;
        for(unsigned us:{70u,999u,1000u,1001u,3999u,4000u,4001u,16000u,16667u,31999u}) {
            reset(p,what,us);
            if(what==Scan)gaokun_capture_scan(42);
            else assert(gkcache::handoff.begin({42,gkproof::frameBase},7,tick));
            gkcache::SubmitWait foreign{250000};
            assert(gkcache::beforeSubmit(32000,&foreign) && locked && !gkcache::presentationReserved());
            const auto width=BASELINE || hz==120?1000u:4000u;
            assert(tick==releaseAt && notices==1 && retakes==blocks && blocks==(us+width-1)/width);
            assert(foreign.spare==250000-(blocks-1)*width && !p.scanFence.hasWaiters());
            total+=retakes;
        }
        std::printf("%uHz %s cases=10 retakes=%u late_us=0\n",hz,what==Scan?"scan":"grant",total);
    }
    hz=60;
    reset(p,CancelAtArm,0);
    gaokun_capture_scan(42);
    assert(gkcache::beforeSubmit() && notices==1 && clears==1 && !blocks);
    // A nearly spent foreign caller budget must leave the owner intact.
    reset(p,Timeout,0);
    gaokun_capture_scan(42);
    gkcache::SubmitWait shortWait{625};
    assert(gkcache::beforeSubmit(625,&shortWait) && !shortWait.spare);
    assert(slice==625 && blocks==1 && gkcache::presentationReserved());
    gaokun_release_scan(42);
    for(unsigned delay:{0u,975u,1300u}) {
        reset(p,Timeout,0,delay);
        gaokun_capture_scan(42);
        tick+=31000;
        assert(gkcache::beforeSubmit() && locked && !gkcache::presentationReserved());
        assert(tick==132000+(BASELINE?delay:std::max(1000u,delay)-1000));
        assert(blocks==unsigned(BASELINE || delay<1000));
        gaokun_release_scan(42);
        std::printf("unlock_us=%u sleep_us=%u\n",delay,blocks?slice:0);
    }
    reset(p,Timeout,0);
    gaokun_capture_scan(42);
    assert(gkcache::beforeSubmit() && tick==132000 && blocks==(BASELINE?32u:8u));
    std::printf("32ms timeout blocks=%u ticket=%u\n",blocks,p.scanFence.active());
    gaokun_release_scan(42);
    for(unsigned delay:{475u,500u,775u}) {
        reset(p,Timeout,0,delay);
        uint32_t producer=42;
        assert(p.scanFence.reserve(producer,tick));
        tick+=31500;
        assert(!p.catchUp(desktop,producer) && producer==42 && !p.scanFence.active());
        assert(tick==132000+(BASELINE?delay:std::max(500u,delay)-500));
        assert(blocks==unsigned(BASELINE || delay<500) && locked);
    }
    // Neither a blanked panel nor an optional guard earns longer sleeps.
    for(bool blank:{false,true}) {
        reset(p,Grant,2250);
        if(blank)assert(gaokun_live_return(false));
        else hz=120;
        assert(gkcache::handoff.begin({42,gkproof::frameBase},7,tick,blank?0u:6000u));
        if(!blank)gkcache::trial.keep();
        assert(gkcache::beforeSubmit() && blocks==3 && tick==releaseAt && notices==1);
        hz=60;
    }
}
void lifetime() {
    for(auto what:{Join,Lost,Timeout,Follow}) {
        LivePanel p;
        reset(p,what,what==Join?200u:500u,what==Timeout?25000u:0u);
        if(what==Follow) {
            uint32_t producer=42;
            assert(p.scanFence.reserve(producer,tick));
            tick+=31500;
            releaseAt=tick+500;
            assert(p.catchUp(desktop,producer) && producer==43 && !p.scanFence.active());
            assert(blocks==1 && slice==500);
            continue;
        }
        p.job.armed=false;
        uint64_t relock=0;
        const auto rc=p.waitOutside(desktop,7,relock);
        assert(locked && !queued && !sleeping && !p.job.armed);
        if(what==Join)assert(!rc && p.joined==1 && !p.pendingHandle && desktop.vm.retired==1);
        else {
            assert(rc==5 && p.stop==5 && p.pendingHandle==7 && !desktop.vm.retired);
            if(what==Lost)assert(blocks==33 && tick==releaseAt);
            else assert(tick==125000+(BASELINE?1000u:0u));
        }
        std::printf("rotation case=%u elapsed_us=%llu retired=%u pinned=%u\n",unsigned(what),
                    (unsigned long long)(tick-100000),desktop.vm.retired,unsigned(!!p.pendingHandle));
    }
}

#if !BASELINE
// The panel is still reading its known-good front. A timeout does not
// authorize a linear store. A later real fence can make that store safe.
void lateScanout() {
    LivePanel p;
    reset(p,Timeout,0,25000);
    enter(p);
    assert(p.takeLease());
    p.job.armed=false;
    uint64_t relock=0;
    assert(p.waitOutside(desktop,7,relock)==5 && p.stop==5);
    assert(p.pendingHandle==7 && !desktop.vm.retired);
    p.releaseLease();
    gaokun_live_drop();
    assert(!gaokun_live_return(false) && p.ubwcScan.active());
    ring.done=43;
    denyGate=true;
    assert(!gaokun_live_return(false) && p.ubwcScan.active());
    denyGate=false;
    unsigned accepted=0;
    for(unsigned i=0;i<120;++i)accepted+=gaokun_live_return(false);
    std::printf("late completion after deadline: linear=%u/120 retired=%u pinned=%u restores=%u stop=%u\n",
        accepted,desktop.vm.retired,unsigned(!!p.pendingHandle),p.ubwcScan.restores,p.stop);
    assert(accepted==120 && !p.pendingHandle && desktop.vm.retired==1 && p.ubwcScan.restores==1);
    assert(!locked && !p.stop && p.job.armed && !p.ubwcScan.active());
}

int postFrame() {
    static uint8_t source[16384];
    auto *src=source+((-uintptr_t(source))&16383);
    alignas(8) static uint8_t dst[8];
    return gaokun_live_present(dst,6400*2560,6400,src,2560*1600*8,2560*8,src,gk_display_submit,
                               nullptr,nullptr,nullptr,nullptr);
}
// No new swap, unmap or blank drives retirement. Vsync may already be
// disarmed, leaving only the session sampler to observe the final DMA.
void lateIdle() {
    for(unsigned period:{8333u,16667u,2000000u}) {
        LivePanel p;
        reset(p,Timeout,0);
        enter(p);
        gaokun_live_drop();
        const auto start=tick;
        p.deferNext=true;
        assert(postFrame()==-1 && tick-start==25000 && blocks==25);
        auto poll=[&] {
            tick+=period;
            const auto now=tick;
            assert(!gaokun_scan_gate(false,false) && !locked && !queued);
            assert(tick==now && blocks==25 && !p.fresh && p.ubwcScan.active());
            assert(!p.ubwcScan.posts && !p.ubwcScan.restores && !p.ubwcScan.activeSlot());
        };
        for(unsigned i=0;i<3;++i)poll();
        assert(p.stop==5 && p.lateFence==43 && p.pendingHandle==7 && !p.job.armed);
        assert(!desktop.vm.attempts);
        if(period==16667) {
            assert(!gaokun_scan_gate(true,false));
            assert(!gaokun_live_return(false)); // no linear blank over a live write
        }
        ring.done=43;
        denyGate=true;
        poll();
        denyGate=false;
        denied=3;
        poll();
        denied=0;
        assert(!desktop.vm.attempts && p.pendingHandle==7 && !p.job.armed);
        poll();
        // Mirror the session's bounded timing-gate retries after idle.
        unsigned tries=0;
        while(tries<80 && !gaokun_scan_gate(true,false)) {++tries; tick+=1000;}
        std::printf("idle DMA period_us=%u stop=%u retired=%u resumed=%u pinned=%u timing_misses=%u\n",
                    period,p.stop,desktop.vm.retired,p.lateResumed,unsigned(!!p.pendingHandle),tries);
        assert(!tries && gaokun_scan_gate(true,true));
        assert(!p.stop && !p.pendingHandle && !p.lateFence && p.job.armed);
        assert(p.lateResumed==1 && p.lateRetired==1 && desktop.vm.attempts==1);
        poll();
        assert(p.held==LivePanel::Idle && !p.takeLease(true) && desktop.vm.attempts==1);
        assert(gaokun_live_return(false) && p.ubwcScan.restores==1 && !p.stopping);
        // Re-enter after a normal blank. Only a fresh frame may be posted.
        enter(p);
        assert(postFrame()==1 && p.fresh==1 && p.ubwcScan.posts==1);
        assert(gaokun_live_return(false) && p.ubwcScan.restores==2);
    }
    // A shutdown veto is permanent. A sampler must not rearm on a later IRQ.
    LivePanel p;
    reset(p,Timeout,0);
    enter(p);
    gaokun_live_drop();
    p.deferNext=true;
    assert(postFrame()==-1 && !gaokun_live_return(true) && p.stopping);
    ring.done=43;
    tick+=2000000;
    assert(!gaokun_scan_gate(false,false) && !desktop.vm.attempts && p.pendingHandle==7);
    assert(p.stop==5 && !p.job.armed && !p.ubwcScan.restores && !p.ubwcScan.posts);
}
void latePollRace() {
    enum Arrival { Swap, Blank, PackedBlank, BadMarker, Expired, Nonsleep };
    for(auto arrival:{Swap,Blank,PackedBlank,BadMarker,Expired,Nonsleep}) {
        LivePanel p;
        reset(p,Timeout,0);
        if(arrival==PackedBlank) {
            p.ubwcScanRequested=false;
            std::vector<uint32_t> src(packed::bytes/4),dst(src.size());
            assert(p.scan.seed(dst.data(),src.data()) && p.scan.acquire(1));
        } else enter(p);
        gaokun_live_drop();
        dropDelay=25000;
        p.deferNext=true;
        assert(postFrame()==-1 && p.held==LivePanel::Posted && !blocks);
        ring.done=43;
        if(arrival==Blank) {
            assert(gaokun_live_take());
            gaokun_live_before_unmap(&desktop.vm,7);
            gaokun_live_drop();
            assert(p.joined==1 && !p.pendingHandle);
        }
        badMarker=arrival==BadMarker;
        action=arrival==Expired?Timeout:Follow;
        freezeMarker=true;
        atMarker=releaseMarker=false;
        sampler=std::thread([] {
            assert(!gaokun_scan_gate(false,false) && atMarker);
        });
        while(!atMarker)std::this_thread::yield();
        assert(!locked && p.stop==5 && p.held==LivePanel::Polling && !p.pendingHandle);
        const auto start=tick;
        const bool blank=arrival==Blank || arrival==PackedBlank;
        if(!blank)gk_display_submit=ring.tail=ring.done=44;
        denied=arrival==Nonsleep?3:0;
        const int result=blank?int(gaokun_live_return(false)):postFrame();
        const bool ok=result==1;
        if(sampler.joinable()) {
            assert(!ok && !p.job.armed && !p.fresh && !p.ubwcScan.restores && !p.scan.restores);
            releaseMarker=true;
            sampler.join();
        }
        freezeMarker=badMarker=false;
        denied=0;
        gk_display_submit=42;
        std::printf("late poll arrival=%u accepted=%u waits=%u wakes=%u us=%u\n",
                    unsigned(arrival),unsigned(ok),blocks,notices,unsigned(tick-start));
        assert(ok==(arrival==Swap || blank));
        if(!ok)assert(result==-1); // never authorize a CPU store on a lost swap
        assert(!locked && !queued && desktop.vm.attempts==1 && p.lateRetired==1);
        assert(blocks==unsigned(arrival!=Nonsleep) && notices==blocks);
        assert(tick-start==(arrival==Nonsleep?0u:arrival==Expired?1000u:125u));
        assert(p.lateResumed==unsigned(arrival!=BadMarker) && p.stop==(arrival==BadMarker?8u:0u));
        assert(p.ubwcScan.posts==unsigned(arrival==Swap) && p.fresh==p.ubwcScan.posts);
        assert(p.ubwcScan.restores==unsigned(arrival==Blank) && p.scan.restores==unsigned(arrival==PackedBlank));
    }
}
void pausePackedPoll(bool repost=false) {
    assert(livePanel->held==LivePanel::Posted && !sampler.joinable());
    expectRepost=repost;
    atMarker=releaseMarker=false;
    freezeRelease=true;
    sampler=std::thread([] {assert(!gaokun_scan_gate(false,false) && atMarker);});
    while(!atMarker)std::this_thread::yield();
    assert(livePanel->held==LivePanel::Polling);
}
// A single blank can land after the private marker check but before Idle.
// A delayed GPU and a newer producer must not grant early access to the GOP.
void latePackedBlank() {
    for(auto handoff:{Follow,Timeout}) {
        LivePanel p;
        reset(p,Timeout,0);
        p.ubwcScanRequested=false;
        std::vector<uint32_t> src(packed::bytes/4,0x12345678),dst(src.size());
        assert(p.takeLease() && p.scan.seed(dst.data(),src.data()));
        p.job.scanTarget=p.scan.acquire(1);
        assert(p.job.scanTarget==packed::gpu(1));
        p.releaseLease();
        gaokun_live_drop();
        dropDelay=25000;
        p.deferNext=true;
        assert(postFrame()==-1 && p.lateFence==43 && p.held==LivePanel::Posted);
        ring.tail=gk_display_submit=44;
        tick+=80000;
        assert(!gaokun_live_return(false) && !gaokun_scan_gate(true,false));
        assert(postFrame()==-1 && p.pendingHandle==7 && !desktop.vm.attempts);
        assert(!p.scan.posts && !p.scan.restores && !p.fresh && !locked);

        ring.done=44;
        action=handoff;
        pausePackedPoll();
        assert(!p.lateFence && !p.stop && p.job.armed);
        assert(!p.pendingHandle && desktop.vm.retired==1 && !locked);
        assert(!gaokun_scan_gate(true,false)); // timing must not steal the lease
        denied=3;
        assert(postFrame()==-1 && !p.fresh && !blocks);
        denied=0;
        const auto start=tick;
        const bool blank=gaokun_live_return(false);
        std::printf("packed after marker: blank=%u waits=%u wakes=%u us=%u restores=%u\n",
                    unsigned(blank),blocks,notices,unsigned(tick-start),p.scan.restores);
        if(sampler.joinable()) {
            assert(!blank && !p.scan.restores && p.scan.active());
            releaseMarker=true;
            sampler.join();
        }
        freezeRelease=false;
        assert(blank==(handoff==Follow));
        assert(blocks==1 && notices==1 && tick-start==(blank?125u:1000u));
        assert(!locked && !queued && p.held==LivePanel::Idle && desktop.vm.attempts==1);
        assert(dst==src && !p.scan.flips && !p.scan.error && p.lateResumed==1);
        if(!blank)assert(gaokun_live_return(false));
        assert(p.scan.restores==1 && p.scan.cpu==1 && !p.scan.posts && !p.scan.active());
        assert(gaokun_scan_gate(true,false) && gaokun_scan_gate(true,true));
        std::fill(src.begin(),src.end(),0x87654321);
        assert(p.takeLease() && p.scan.seed(dst.data(),src.data()) && dst==src && p.scan.acquire(1));
        p.releaseLease();
        gk_display_submit=42;
    }
}
// A normal poll can publish Posted again. A contended blank must not
// turn one late link into a blocking drain and a sticky RGB565 error.
void packedBlankRepost() {
    using namespace GaokunDpuProbe;
    for(bool split:{false,true}) {
        LivePanel p;
        reset(p,Follow,0);
        p.ubwcScanRequested=false;
        gaokun_live_drop();
        std::vector<uint32_t> src(packed::bytes/4,0x12345678),dst(src.size());
        assert(p.takeLease() && p.scan.seed(dst.data(),src.data()) && p.scan.acquire(1));
        assert(p.scan.present(1,true,true));
        p.releaseLease();
        assert(p.held==LivePanel::Posted && !p.lateFence && p.scan.posts==1);
        p.bus.pause();
        auto &slave=p.bus.regs[(kIntf2Base+kIntfFrameCntOff)/4];
        if(split)--slave;
        const auto start=p.bus.us();
        pausePackedPoll(split);
        assert(p.scan.flips==unsigned(!split));
        const bool blank=gaokun_live_return(false);
        std::printf("packed handoff: split=%u blank=%u bus_us=%u drains=%u error=%u cpu=%u\n",
                    unsigned(split),unsigned(blank),unsigned(p.bus.us()-start),
                    p.scan.drains,p.scan.error,p.scan.cpu);
        assert(!sampler.joinable() && blocks==1 && notices==1 && !queued && !locked);
        freezeRelease=expectRepost=false;
        assert(blank==!split && !p.scan.drains && !p.scan.error);
        assert(p.scan.cpu==unsigned(blank) && p.scan.restores==unsigned(blank) && dst==src);
        if(split) {
            assert(p.bus.us()==start && p.scan.held() && p.held==LivePanel::Posted);
            ++slave;
            assert(!gaokun_scan_gate(false,false) && p.held==LivePanel::Idle);
            assert(gaokun_live_return(false));
        }
        assert(p.scan.flips==1 && p.scan.restores==1 && p.scan.cpu==1 && p.scan.available());
    }
}
void lateStress() {
    constexpr unsigned rounds=512;
    int rejected=0;
    for(unsigned i=0;i<rounds;++i) {
        LivePanel p;
        reset(p,Timeout,0,25000);
        enter(p);
        gaokun_live_drop();
        p.deferNext=true;
        assert(postFrame()==-1 && p.stop==5 && p.lateFence==43 && p.lateCount==1);
        assert(p.ubwcScan.active() && !p.ubwcScan.restores && !p.ubwcFailed);
        for(unsigned j=0;j<8;++j) {
            assert(postFrame()==-1 && !gaokun_live_return(false));
            assert(!desktop.vm.retired && p.pendingHandle==7 && !p.job.armed && !locked);
            ++rejected;
        }
        assert(!p.ubwcScan.restores && !p.ubwcScan.posts);
        ring.done=43;
        if(i&1) {
            assert(gaokun_live_take());
            gaokun_live_before_unmap(&desktop.vm,8);
            gaokun_live_before_unmap(nullptr,7);
            assert(!desktop.vm.retired);
            gaokun_live_before_unmap(&desktop.vm,7);
            gaokun_live_before_unmap(&desktop.vm,7);
            assert(p.joined==1 && !p.pendingHandle && !p.job.armed && p.stop==5);
            gaokun_live_drop();
        }
        if(i&2) {
            assert(postFrame()==1 && p.fresh==1 && !p.ubwcScan.restores);
            assert(p.ubwcScan.posts==1);
        }
        assert(gaokun_live_return(false) && p.ubwcScan.restores==1);
        assert(!locked && !p.stop && !p.lateFence && p.job.armed && !p.pendingHandle);
        assert(p.lateResumed==1 && p.lateRetired==1 && desktop.vm.retired==1);
    }
    std::printf("late stress: resumed=%u pending vetoes=%d unmap joins=%u fresh posts=%u\n",
                rounds,rejected,rounds/2,rounds/2);
}
void latePaths() {
    // A newer in-order completion is sufficient for this rotation. Reuse
    // the same lease across many timeouts, including synchronous submit.
    LivePanel p;
    for(unsigned cycle=0;cycle<128;++cycle) {
        reset(p,cycle%2?Lost:Timeout,500);
        enter(p);
        assert(p.takeLease());
        p.job.armed=false;
        if(cycle%2) {
            uint64_t relock=0;
            assert(p.waitOutside(desktop,7,relock)==5);
        } else {
            p.pendingHandle=7;
            assert(p.finish(desktop,p.waitBudget) && p.stop==5);
        }
        p.releaseLease();
        gaokun_live_drop();
        assert(!gaokun_live_return(false) && p.ubwcScan.active());
        ring.done=ring.tail=45;
        assert(gaokun_live_return(false) && !p.ubwcScan.active());
        assert(!p.stop && !p.lateFence && p.job.armed && desktop.vm.retired==1);
        assert(p.lateCount==cycle+1 && p.lateRetired==cycle+1 && p.lateResumed==cycle+1);
    }
    // Private scratch does not alias the panel. A renderer delay must
    // not turn a working linear fallback into a black screen.
    reset(p,Timeout,0,25000);
    p.job.armed=false;
    p.job.scanTarget=0;
    uint64_t relock=0;
    assert(p.waitOutside(desktop,7,relock)==5);
    gaokun_live_drop();
    assert(gaokun_live_return(false) && postFrame()==0 && p.pendingHandle==7);
    ring.done=43;
    assert(gaokun_live_return(false) && !p.pendingHandle && p.job.armed && !p.stop);
    std::puts("late paths: 64 synchronous, 64 spurious IRQ, later fence and private CPU fallback passed");
}
// Consecutive timeouts on one panel. Each next rotation sees a newer
// producer, so the previous DMA completion must not retire it on retry.
void lateRetryCleanup() {
    constexpr unsigned rounds=256;
    LivePanel p;
    reset(p,Timeout,0);
    for(unsigned i=0;i<rounds;++i) {
        const uint32_t producer=42+2*i;
        const uint32_t seq=producer+1;
        // Keep the prior completion, clock, lease and scan state across jobs.
        assert(locked && !queued && !sleeping && !p.pendingHandle && p.job.armed);
        assert(!p.stop && !p.lateFence && !p.scanFence.active() && !p.scanFence.hasWaiters());
        if(i)assert(ring.done==seq-2);
        ring.tail=ring.expectedSeq=p.job.seq=seq;
        gk_display_submit=producer;
        desktop.vm={};
        blocks=0;
        enter(p);
        gaokun_capture_scan(producer);
        gaokun_release_scan(producer-2);
        assert(p.scanFence.active()==producer && !gkcache::beforeSubmit(0));
        gaokun_live_drop();
        dropDelay=(i&1)?25000:0;
        const auto start=tick;
        p.deferNext=true;
        assert(postFrame()==-1 && tick-start==25000 && blocks==((i&1)?0u:25u));
        assert(!queued && !sleeping && !locked && p.stop==5 && p.lateFence==seq);
        assert(p.pendingHandle==7 && !p.job.armed && p.lateCount==i+1);
        assert(gaokun_live_take());
        assert(!p.scanFence.active() && !gkcache::presentationReserved() && gkcache::beforeSubmit());
        assert(!gkcache::rotationReads(&desktop.vm,7));
        gaokun_live_before_unmap(&desktop.vm,7);
        gaokun_live_drop();
        assert(!gaokun_live_return(false) && postFrame()==-1);
        assert(!desktop.vm.attempts && p.pendingHandle==7 && p.lateRetired==i);
        ring.done=seq;
        if(i&2) {
            assert(gaokun_live_take());
            gaokun_live_before_unmap(&desktop.vm,7);
            gaokun_live_before_unmap(&desktop.vm,7);
            gaokun_live_drop();
        }
        denyGate=true;
        assert(!gaokun_live_return(false) && postFrame()==-1);
        assert(!locked && p.lateFence==seq && p.stop==5 && !p.job.armed);
        assert(p.ubwcScan.active() && p.ubwcScan.restores==i && !p.ubwcScan.posts);
        denyGate=false;
        assert(gaokun_live_return(false) && !locked && !p.ubwcScan.active());
        assert(!p.stop && !p.lateFence && !p.pendingHandle && p.job.armed);
        assert(p.lateResumed==i+1 && p.lateRetired==i+1 && p.ubwcScan.restores==i+1);
        assert(gaokun_live_take());
        gaokun_live_before_unmap(&desktop.vm,7);
        assert(desktop.vm.attempts==1 && desktop.vm.retired==1);
    }
    assert(p.joined==rounds/2 && !p.scanFence.active() && !p.scanFence.hasWaiters());
    gk_display_submit=42;
    std::printf("late cleanup: sequential=%u joined=%u resumed=%u restores=%u\n",
                rounds,p.joined,p.lateResumed,p.ubwcScan.restores);
}
void lateVetoes() {
    for(unsigned i=0;i<10;++i) {
        LivePanel p;
        reset(p,Timeout,0,25000);
        enter(p);
        gaokun_live_drop();
        p.deferNext=true;
        assert(postFrame()==-1 && p.stop==5);
        ring.done=43;
        if(i==0)denyGate=true;
        if(i==1)rendererInvalid=true;
        if(i==2)platform.events.fatal=true;
        if(i==3)platform.events.stopping=1;
        if(i==4)ring.tail=42;
        if(i==5)badMarker=true;
        if(i==6)p.job.seq=44;
        if(i==7)desktop.vm.fail=true;
        if(i==8)ring.broken=true;
        if(i==9)p.halt(7);
        for(unsigned j=0;j<16;++j) {
            assert(!gaokun_scan_gate(false,false) && !p.lateResumed);
            assert(!gaokun_live_return(false) && postFrame()==-1);
            assert(p.ubwcScan.active() && !p.ubwcScan.restores && !p.ubwcScan.posts);
            assert(p.stop && !p.job.armed && !p.lateResumed && !locked);
            assert(desktop.vm.retired==(i==5) && p.pendingHandle==(i==5?0:7));
        }
        assert(desktop.vm.attempts==unsigned(i==5 || i==7));
        denyGate=badMarker=rendererInvalid=false;
        platform.events={};
    }
    std::puts("late vetoes: gate, invalid renderer, fault, shutdown, range, marker, identity, VM, ring, sticky fault passed");
}
#endif
#include "ordered_waiters.inc"
#if !BASELINE
namespace gkproof { uint64_t activeEnd=isolatedEnd; }

// Reuse one backing array across jobs. The cold scan, lazy index and
// retirement pass must agree even if every low byte collides.
void cacheHandoff() {
    using namespace gkcache;
    struct Memory {
        unsigned pins=1;
        unsigned deviceReferences() const {return pins;}
        uint64_t bytes() const {return gkproof::bytes;}
        bool imported() const {return true;}
        bool readOnly() const {return false;}
        bool quarantined() const {return false;}
        bool writeCombined() const {return false;}
        unsigned spanCount() const {return 1;}
    } memory;
    struct Mapping {
        Memory *memory;
        uint64_t handle=7,iova=gkproof::frameBase;
        unsigned jobs=0,shareability=2,permissions=3,mapped_spans=1,spans=1;
        bool coherent=false,writeback=false;
    } m{&memory};
    for(unsigned n:{7u,8u,flexEntries}) {
        LivePanel p;
        hz=60;
        reset(p,Grant,4001);
        enter(p);
        Counters c{};
        c.mode=scoped;
        c.wcFrames=2;
        c.flex=1;
        c.liveInputBytes=gkproof::bytes;
        assert(c.armIdle(true));
        uint64_t refs[flexEntries]{};
        for(unsigned i=0;i<n;++i)refs[i]=(uint64_t(i+1)<<32)|7u;
        // A full job includes eight leading IBs. Publish sees only the
        // manifest, and retire builds a separate index over the entire job.
        const unsigned ibs=n>flexLimit?n-flexLimit:0;
        unsigned checks=0;
        auto skip=[&](ReferenceSet &set,bool publish,unsigned jobs,bool wc=true) {
            m.jobs=jobs;
            memory.pins=1+jobs;
            return skipFrame(c,m,set,publish,true,[&](const Memory *) {
                ++checks;
                return wc;
            },true,&desktop.vm);
        };
        {
            ReferenceSet cold(refs+ibs,n-ibs), retire(refs,n);
            assert(skip(cold,true,0) && skip(cold,true,0) && skip(retire,false,0));
            assert(!checks && c.read(IdlePublish)==2 && c.read(IdleRetire)==1);
        }
        // A short caller timeout cannot revoke the grant. The next waiter
        // must see exactly one wake and pay only for actual timed-out slices.
        assert(handoff.begin({42,gkproof::frameBase},7,tick));
        const auto epoch=gaokun_flush_epoch();
        SubmitWait first{625}, next{5000};
        assert(beforeSubmit(625,&first) && first.dropped && first.slept && !first.spare);
        assert(locked && rotationPending() && tick+3376==releaseAt && !notices);
        assert(beforeSubmit(5000,&next) && next.dropped && next.slept && next.spare==5000);
        assert(locked && !rotationPending() && tick==releaseAt && notices==1 && blocks==2);
        assert(!queued && !sleeping && gaokun_flush_epoch()==epoch && !desktop.vm.retired);

        // The queued rotation pins the source but has not completed DMA.
        p.job.armed=false;
        p.pendingHandle=7;
        refs[n-1]=7;
        ReferenceSet hot(refs+ibs,n-ibs), retire(refs,n);
        assert(skip(hot,true,2) && skip(hot,true,2) && skip(retire,false,1));
        assert(!skip(retire,false,1,false));
        assert(checks==4 && c.read(WcRotation)==3 && c.read(WcAttr)==1);
        p.pendingHandle=0;
        p.job.armed=true;
        assert(!skip(retire,false,1)); // An unexplained pin must veto omission.
        assert(c.read(WcHeld)==1 && c.read(IdleBusy)==1 && checks==4);
        assert(skip(retire,false,0) && checks==5 && c.read(WcRetire)==1);
        assert(c.read(IdleReferenced)==1 && c.read(IdlePublish)==2 && c.read(IdleRetire)==1);
        assert(!c.read(WcPublish) && !c.read(WcDenied) && !c.read(IdleUnknown));
        std::printf("cache handoff n=%u idle=2/1 rotation=3 wcChecks=%u wakes=%u blocks=%u\n",
                    n,checks,notices,blocks);
    }
}
#endif
int main() {
    std::setbuf(stdout,nullptr);
    std::puts(BASELINE?"baseline":"candidate");
#if !BASELINE
    lateScanout();
    lateIdle();
    latePollRace();
    latePackedBlank();
    packedBlankRepost();
    lateStress();
    latePaths();
    lateVetoes();
    lateRetryCleanup();
#endif
    reentry();
    schedule();
    lifetime();
    checkWaiters();
#if !BASELINE
    cacheHandoff();
#endif
}
