// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include "GaokunPerProcPace.h"
#include "GaokunCache.h"

using event_t=void*;
constexpr int THREAD_UNINT=0, THREAD_WAITING=1, THREAD_AWAKENED=2, THREAD_TIMED_OUT=3, THREAD_RESTART=4, NSEC_PER_USEC=1000;
constexpr int kIOReturnNotReady=9, kIOReturnSuccess=0, NativeAdrenoMethodSubmit=5;
constexpr unsigned origin=200000, budget=gkpace::kForeignBudgetUs;
enum Case {Clear,Drain,Close,VmPoison,Poison,FailedRead,InterruptedScan,Rollback,Fresh,
           InterruptCapture,LastCapture,LastGrant,EarlyGrant,NearDeadline,ReCapture,ChangedScan,InScanClose,
           InterruptGrant,LastDoubleWait,FollowOk,FollowTailChange,FollowStop,FollowTimeout,FollowRelease,
           UnlockCapture};
Case mode;
uint64_t t,proofAge=17000;
unsigned drops, retakes, dispatches, rotations, flushes, slice, hz, captures, gateWakes;
bool locked, irqLocked;
uint64_t mach_absolute_time(){return t*24;}
void absolutetime_to_nanoseconds(uint64_t ticks,uint64_t *ns){*ns=ticks*1000/24;}
event_t event;
struct IOSimpleLock{} irq;
IOSimpleLock* IOSimpleLockAlloc(){return &irq;}
void IOSimpleLockFree(IOSimpleLock*){assert(false);}
bool IOSimpleLockLockDisableInterrupt(IOSimpleLock*){assert(!irqLocked);irqLocked=true;return true;}
void IOSimpleLockUnlockEnableInterrupt(IOSimpleLock*,bool){assert(irqLocked);irqLocked=false;}
bool preemption_enabled(){return true;}
bool ml_get_interrupts_enabled(){return true;}
bool ml_at_interrupt_context(){return false;}
void thread_wakeup(event_t){}
void* current_thread(){return nullptr;}
void clear_wait(void*,int){}
extern "C" void gaokun_release_scan(uint32_t);
bool orderedTicket(event_t);
int assert_wait_timeout(event_t e,int intent,unsigned us,unsigned scale){
    assert(!locked&&!irqLocked&&intent==THREAD_UNINT&&scale==1000&&us>0);
    assert(us<=1000 || (us<=4000 && hz==60 && orderedTicket(e)));
    // At 120 Hz the replacement scan cancels while the next wait is
    // registered. Its release wakes the ticket, never the CP flush epoch.
    if(mode==ChangedScan && hz==120 && rotations==32)gaokun_release_scan(43);
    event=e; slice=us; return THREAD_WAITING;
}
int thread_block(void*);
#include "GaokunWait.inc"
uint32_t gaokun_scan_waiter, gk_display_tick[2], gk_query[4], gk_display_submit=42;
void IOLockLock(int){assert(!locked&&!irqLocked);locked=true;++retakes;}
void capture();
void IOLockUnlock(int){
    assert(locked&&!irqLocked);locked=false;++drops;
    if(mode==UnlockCapture && drops==1){
        // Descheduled until the deadline. The display reader gets the gate
        // before this submitter has registered its first flush wait.
        t+=budget;
        capture();
    }
}
bool IOLockTryLock(int i){if(locked)return false;IOLockLock(i);return true;}
bool gaokun_display_gate_available(){assert(!irqLocked);return !locked;}
bool gaokun_descriptor_isolated(){return true;}
struct Unit {
    uint32_t tail=42,done=41;
    bool dead=false;
    bool poisoned(){assert(locked);return dead;}
    uint32_t lastSubmitted(){assert(locked);return tail;}
    int fenceValue(uint32_t *v){assert(locked);*v=done;return mode==FailedRead;}
} ring,vm,submit,privateVm;
struct Clock { uint64_t (*now_us)(void*)=[](void*){assert(locked);return t;}; void *cookie{}; };
struct Global { Unit *ring, *vm, *submit; Clock clock; int lock; unsigned published; } g{&ring,&vm,&submit,{},1,1};
struct Core {
    int dispatch(int,const void*,size_t,void*,size_t,Clock*){assert(locked);++dispatches;++ring.tail;return 0;}
} core;
struct Client {
    bool live_=true,draining_=false,perProc_=true;
    Unit *procVmObj_=&privateVm;
    Core *core_=&core;
} client;
namespace gaokun {
struct NmPort {static uint64_t monotonicUs(){return t;}};
#include "gate.inc"
struct Events { unsigned stopping=0; };
struct Platform { Events events; } platform;
bool faulted(Events&){return false;}
bool gaokun_wc_pages(){return true;}
bool gaokun_sw_pages(){return true;}
struct Desktop {
    struct Vm {
        unsigned nextHandle(){assert(locked);return 5;}
        bool panelMapping(uint64_t h,uint64_t va,uint64_t sz,uint64_t *stamp,bool publish,
                          bool(*)(),bool(*)(),bool *sw){
            assert(locked&&!publish);*stamp=t-proofAge;*sw=false;
            return h==1&&va==gkproof::frameBase&&sz==gkproof::bytes;
        }
    } vm;
    Unit *ring=&::ring;
    Platform *platform=&gaokun::platform;
} desktop, *published=&desktop;
struct Panel {
    bool orderedScan=true,split=true,ubwcScanRequested=true,flow=true,softwareView=false;
    bool postFenceRequested=true,nativeView=true,guardStream=true,postResize=true,guard120=false;
    unsigned descriptorFast=2,blocked=0,guarded=0,swGrants=0,overlapped=0;
    unsigned pendingHandle=0,scanWaits=0,caughtUp=0,scanMisses=0;
    struct {bool armed=true;} job;
    unsigned stop=0,stopping=0,aborts=0,expiredBefore=0,expiredSeen=0,scanOnline=1;
    gkproof::ScanFence scanFence;
    gkproof::Recovery recovery;
    struct {unsigned flips=2,restores=0,ubwcErrors=0;} ubwcScan;
    unsigned get(unsigned n) const {return n;}
    void bump(unsigned &n){++n;}
#include "catchup.inc"
} panel,*livePanel=&panel;
unsigned gaokun_runtime_hz(){return hz;}
}
bool gaokun_descriptor_source(){return true;}
#define GK_BOOT_ARG(key,p,n) ((*(p)=1),true)
namespace gkcache {
#include "before.inc"
}
bool orderedTicket(event_t e) {
    return e==&gaokun::panel.scanFence.ticket || e==&gkcache::handoff.ticket;
}
namespace gaokun {
#include "capture.inc"
}
extern "C" void gaokun_capture_scan(uint32_t);
#include "query.inc"
uint32_t requestGrant(unsigned producer, bool wrongVm=false){
    assert(locked);
    gkcache::Manifest m{};
    m.flags=3;m.sequence=77;m.count=1;
    m.entries[0]={99,0,0x80000000u|uint32_t(gkproof::bytes/4096)};
    gkcache::Plan plan{};
    assert(plan.resolve(m,[](uint64_t h,uint64_t &out,uint64_t &n,unsigned &flags){
        out=1;n=gkproof::bytes;flags=3;return h==99;
    })==gkcache::Complete);
    void *owner=wrongVm?(void*)&privateVm:(void*)&gaokun::desktop.vm;
    return gkcache::checkPresent(owner,{producer,gkproof::frameBase},producer,ring.lastSubmitted(),
                                m.sequence,m,plan);
}
void seedHistory(){
    const auto start=t;
    IOLockLock(g.lock);
    gkcache::stream={};
    for(unsigned f=34;f<42;f+=2){
        t=start-(42-f)*17000;
        ring.tail=f;ring.done=f-1;
        assert(!requestGrant(f));
    }
    t=start;ring.tail=42;ring.done=41;
    assert(!requestGrant(42,true)&&!gkcache::rotationPending());
    IOLockUnlock(g.lock);
}
void capture(){
    uint32_t issued=0,done=0;
    assert(readGaokunFences(&issued,&done,nullptr,true));
    assert(done<issued&&gaokun::panel.scanFence.active()==issued);
    ++captures;
}
int thread_block(void*){
    assert(!locked&&!irqLocked);
    t+=slice;
    if(event!=&flushEpoch){
        ++rotations;
        if(mode==InScanClose){client.live_=false;client.procVmObj_=nullptr;gaokun::gaokun_release_scan(42);}
        if(mode==InterruptedScan){ring.done=42;return THREAD_RESTART;}
        if(mode==ChangedScan && rotations==1){
            gaokun::gaokun_release_scan(42);
            IOLockLock(g.lock);
            ring.done=42;ring.tail=gk_display_submit=43;
            IOLockUnlock(g.lock);
            capture();
            ring.done=43;
            return THREAD_AWAKENED;
        }
        if(mode==ReCapture && t>=origin+31000u*captures && captures<10){
            t=origin+31000u*captures;
            gaokun::gaokun_release_scan(42);
            capture();
            return THREAD_AWAKENED;
        }
        if(mode==EarlyGrant && t>=origin+4000u) {
            t=origin+4000u;
            IOLockLock(g.lock);
            gkcache::queuedRotation(42,1,0x20000000);
            ring.done=42;
            IOLockUnlock(g.lock);
            return THREAD_AWAKENED;
        }
        assert(rotations<=320);
        return THREAD_TIMED_OUT;
    }
    ++flushes;
    assert(flushes<=251);
    switch(mode){
        case Clear: ring.done=42;signalFlush();return THREAD_AWAKENED;
        case Drain: client.draining_=true;return THREAD_RESTART;
        case Close: client.live_=false;client.procVmObj_=nullptr;return THREAD_RESTART;
        case VmPoison: privateVm.dead=true;return THREAD_RESTART;
        case Poison: ring.dead=true;return THREAD_RESTART;
        case Rollback: t=0;return THREAD_RESTART;
        case Fresh: return THREAD_RESTART;
        case InterruptCapture: capture();return THREAD_RESTART;
        case LastCapture: if(flushes==250)capture();break;
        case LastDoubleWait: if(flushes==250)gaokun_scan_waiter=1;break;
        case LastGrant:
            // Issue four qualifying compositor queries during the wait.
            // Each preceding even producer has been rotated by the next query.
            if((flushes%46==0&&flushes<=184)||flushes==250){
                const unsigned producer=flushes==250?42:32+2*(flushes/46);
                IOLockLock(g.lock);
                ring.done=producer-1;ring.tail=gk_display_submit=producer;
                const auto grant=requestGrant(producer);
                assert(grant==(producer==42?gkproof::granted:0u));
                IOLockUnlock(g.lock);
            }break;
        case EarlyGrant: case InterruptGrant:
            if(flushes==1){
                IOLockLock(g.lock);
                assert(requestGrant(42)==gkproof::granted);
                IOLockUnlock(g.lock);
                if(mode==InterruptGrant)return THREAD_RESTART;
            }break;
        case NearDeadline: if(flushes==249)capture();break;
        case FollowOk: ring.done=ring.tail;signalFlush();return THREAD_AWAKENED;
        case FollowTailChange: ++ring.tail;break;
        case FollowStop: gaokun::panel.stopping=1;break;
        case FollowRelease: gaokun::gaokun_release_scan(42);break;
        default:break;
    }
    return THREAD_TIMED_OUT;
}
int runCore(Client *connection, unsigned method){
    const void *input=nullptr;void *output=nullptr;size_t input_size=0,output_size=0;
    int status=kIOReturnNotReady;
    IOLockLock(g.lock);
#include "dispatch.inc"
    IOLockUnlock(g.lock);
    return status;
}
void check(Case what, const char*name, unsigned method, bool verbose){
    using namespace gaokun;
    mode=what;ring={};privateVm={};client={};panel={};g.published=1;
    gkcache::handoff={};gkcache::trial.keep();
    drops=retakes=dispatches=rotations=flushes=captures=gateWakes=0;t=origin;
    gk_display_submit=42;gaokun_scan_waiter=0;
    if(mode==LastGrant){gkcache::stream={};ring.tail=33;ring.done=32;}
    if(mode==EarlyGrant||mode==InterruptGrant)seedHistory();
    if(mode==InScanClose||mode==ReCapture||mode==InterruptedScan||mode==ChangedScan)capture();
    const int status=runCore(&client,method);
    assert(!locked&&!irqLocked&&retakes==drops&&!sleeping&&dispatches==unsigned(!status));
    if(what==Clear || what==EarlyGrant)assert(!status);
    if(what==Drain||what==Close||what==VmPoison||what==Poison||what==FailedRead||what==InScanClose)assert(status);
    if(what==Rollback)assert(status);
    if(what!=Rollback)assert(t>=origin && t-origin<=budget);
    if(!status)assert(!panel.scanFence.remaining(t) && !gkcache::handoff.remaining(t));
    if(mode==LastCapture||mode==InterruptCapture||mode==NearDeadline)
        assert(status && panel.scanFence.remaining(t)>0);
    if(mode==ChangedScan||mode==InterruptedScan)assert(!status);
    if(mode==ChangedScan && hz==120)assert(!flushes && t-origin==gkproof::Handoff::budget);
    if(mode==LastDoubleWait)assert(!status && t-origin==budget);
    if(mode==UnlockCapture)
        assert(status==kIOReturnNotReady && !dispatches && !flushes && !rotations && captures==1 &&
               t-origin==budget && panel.scanFence.remaining(t)==gkproof::ScanFence::budgetUs);
    if(mode==LastGrant||mode==InterruptGrant)assert(status && gkcache::handoff.remaining(t)==32000);
    if(verbose)std::printf("%-17s rc=%d dispatch=%u us=%llu sleep=%u rotation=%u scanLeft=%u grantLeft=%u locks=%u/%u\n",name,status,dispatches,
        (unsigned long long)(t>=origin?t-origin:0),flushes,rotations,panel.scanFence.remaining(t),gkcache::handoff.remaining(t),retakes,drops);
}
void ownerExclusion(){
    using namespace gaokun;
    mode=Clear;t=origin;ring={};panel={};gk_display_submit=42;gkcache::handoff={};
    seedHistory();
    capture();
    IOLockLock(g.lock);
    assert(!requestGrant(42)&&!gkcache::handoff.active()&&panel.scanFence.active()==42);
    gaokun_release_scan(41);
    assert(panel.scanFence.active()==42);
    gaokun_release_scan(42);
    proofAge=gkproof::lifetimeUs+1;
    t+=proofAge;
    assert(!requestGrant(42)&&!gkcache::handoff.active());
    IOLockUnlock(g.lock);
    proofAge=17000;
    seedHistory();
    IOLockLock(g.lock);
    proofAge=gkproof::lifetimeUs;
    assert(requestGrant(42)==gkproof::granted&&gkcache::handoff.active()==42);
    gaokun_capture_scan(42);
    assert(!panel.scanFence.active()&&gkcache::handoff.active()==42);
    gaokun_release_scan(42);
    assert(gkcache::handoff.active()==42);
    gkcache::queuedRotation(42,1,gkproof::frameBase);
    assert(!gkcache::handoff.active());
    IOLockUnlock(g.lock);
    proofAge=17000;
    assert(retakes==drops);
}
void follow(Case test){
    using namespace gaokun;
    t=origin;mode=test;panel={};ring={};gkcache::handoff={};gk_display_submit=42;
    gaokun_scan_waiter=0;
    flushes=0;
    capture();
    IOLockLock(g.lock);
    // A page table switch can add a NOP after capturing producer 42.
    uint32_t producer=42;
    ring.done=42;ring.tail=43;
    t+=gkproof::ScanFence::budgetUs-501;
    const bool ok=panel.catchUp(desktop,producer);
    assert(ok==(test==FollowOk)&&producer==(ok?43u:42u));
    assert(!panel.scanFence.active()&&flushes==1&&slice==501&&locked&&!sleeping);
    assert(t==origin+gkproof::ScanFence::budgetUs);
    IOLockUnlock(g.lock);
    assert(retakes==drops);
}
int main(){
 const char *names[]={"normal","drain","close","vm_poison","ring_poison","failed_read","interrupted_scan","clock_rollback","interrupt","interrupt_capture","deadline_capture","deadline_grant","early_grant","near_deadline","repeat_capture","changed_scan","in_scan_close","interrupt_grant","last_double_wait"};
 for(auto rate:{60,120})for(auto method:{unsigned(NativeAdrenoMethodSubmit),gkcache::method,gkcache::flexMethod}){
    hz=rate;
    for(int i=Clear;i<=LastDoubleWait;++i)check(Case(i),names[i],method,hz==60&&method==5);
    check(UnlockCapture,"unlock_capture",method,hz==60&&method==5);
 }
 for(int i=FollowOk;i<=FollowRelease;++i)follow(Case(i));
 ownerExclusion();
 std::puts("checks completed, 3 methods x 2 rates x 20 scenarios plus 5 catchUp boundaries and owner exclusion");
}
