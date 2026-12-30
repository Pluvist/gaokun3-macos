// SPDX-License-Identifier: BSD-2-Clause-Patent
// Deterministic host schedule. No hardware, wall-clock or energy assumptions.
#include <algorithm>
#include <atomic>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <thread>
#include <vector>
#include "GaokunDpuUbwcRot.h"
using namespace gaokun;
#include "buses.inc"
#include "locks.inc"
using event_t=uint32_t *;
enum { THREAD_UNINT, THREAD_WAITING, THREAD_AWAKENED, THREAD_TIMED_OUT, THREAD_RESTART,
       NSEC_PER_USEC=1000 };
enum Mode { Normal, BeforeQueue, InQueue, Reject, NoRelease, Nonsleep, Spurious, Reacquire, DispatchDelay,
            BeforeDemand, ReleaseOnReject, ReclaimOnReject };
Mode mode;
bool preemption_enabled(){return mode!=Nonsleep;}
bool ml_get_interrupts_enabled(){return true;}
bool ml_at_interrupt_context(){return false;}
int current_thread(){return 1;}
void thread_wakeup(event_t);
void clear_wait(int,int);
int assert_wait_timeout(event_t,int,unsigned,unsigned);
int thread_block(void *);
#include "GaokunWait.inc"
bool readFault,cancelProbe;
#include "driver.inc"
bool tracking;
void sleepOne();
void releaseOwner();
#include "display.inc"

unsigned nowUs,releaseAt,blocks,pauses,timeouts,notices,cancels,empty,callbacks;
bool delivered;
event_t queued;

void releaseOwner() {
    assert(livePanel->timingGate && livePanel->held==LivePanel::Owned);
    assert(gaokun_scan_gate(true,true));
    assert(!livePanel->timingGate && livePanel->held==LivePanel::Idle);
}
void thread_wakeup(event_t key) {
    assert(key==&livePanel->held && !livePanel->timingGate && livePanel->held==LivePanel::Idle);
    ++notices;
    if(!queued){++empty;return;}
    assert(queued==key);
    delivered=true;
}
int assert_wait_timeout(event_t key,int how,unsigned us,unsigned scale) {
    assert(!queued && key==&livePanel->held && us==1000 && how==THREAD_UNINT && scale==1000);
    if(mode==ReleaseOnReject || mode==ReclaimOnReject) {
        assert(!notices); // A failed registration must not spin.
        releaseOwner();
        if(mode==ReclaimOnReject)assert(gaokun_scan_gate(true,false));
        return THREAD_RESTART;
    }
    if(mode==Reject)return THREAD_RESTART;
    if(mode==BeforeQueue)releaseOwner();
    queued=key;
    delivered=false;
    if(mode==InQueue)releaseOwner();
    return THREAD_WAITING;
}
void clear_wait(int self,int why) {
    assert(self==1 && why==THREAD_AWAKENED && queued);
    ++cancels;
    queued=nullptr;
}
bool due(){return livePanel->timingGate && mode!=NoRelease && releaseAt<=nowUs+1000;}
void sleepOne() {
    ++pauses;
    if(due()) {
        releaseOwner();
        if(mode==Reacquire && pauses==1) {
            assert(gaokun_scan_gate(true,false));
            // Same two releases at 200 and 500 us as the event path.
            releaseAt+=300;
            assert(due());
            releaseOwner();
        }
    }
    nowUs+=1000;
    if(mode==DispatchDelay && !livePanel->timingGate)nowUs+=400;
}
int thread_block(void *) {
    assert(queued && !delivered);
    ++blocks;
    if(mode==Spurious && blocks==1) {
        queued=nullptr;
        return THREAD_AWAKENED;
    }
    if(due()){
        nowUs=releaseAt;
        releaseOwner();
        assert(delivered);
        if(mode==Reacquire && blocks==1) {
            // Another timing switch takes the lease before the presenter runs.
            assert(gaokun_scan_gate(true,false));
            releaseAt+=300;
        }
        if(mode==DispatchDelay)nowUs+=400;
    } else {
        nowUs+=1000;
        ++timeouts;
    }
    queued=nullptr;
    return delivered?THREAD_AWAKENED:THREAD_TIMED_OUT;
}
void reset(Mode how,unsigned when) {
    mode=how;
    releaseAt=when;
    assert(!queued);
    nowUs=blocks=pauses=timeouts=notices=cancels=empty=0;
}
void enter(LivePanel &p) {
    using namespace dpu_ubwc_rot;
    livePanel=&p;
    const SurfaceDesc desc[]={fullUbwcSurface(1,true),fullUbwcSurface(0,true)};
    assert(p.ubwcScan.preflight(16,true) && p.ubwcScan.enter(desc,2,Orientation::ClockwiseMac));
    p.nextSlot=1;
}
void tick(){assert(!gaokun_scan_gate(false,false));}
void latch(LivePanel &p) {
    auto &s=p.ubwcScan;
    const auto before=s.flips;
    assert(s.held());
    tick();
    p.bus.pause();
    using namespace GaokunDpuProbe;
    auto &slave=p.bus.regs[(kIntf2Base+kIntfFrameCntOff)/4];
    --slave;
    tick();
    assert(s.held() && s.flips==before);
    ++slave;
    tick();
    assert(!s.held() && s.flips==before+1);
}
void callback(void *){assert(irqLock.held);++callbacks;}
bool ready(uint32_t target) {
    uint32_t issued=0,retired=0,detail[3]{};
    assert(gaokun_display_query(target,&issued,&retired,detail) && issued==ring.tail && retired<=issued);
    if(retired==issued){native_adreno_disarm_display_watch();return true;}
    native_adreno_arm_display_watch(0,0,issued,false);
    return false;
}
void frames(unsigned hz,bool contention) {
    LivePanel p;
    enter(p);
    auto &s=p.ubwcScan;
    assert(gaokun_live_return(false) && !s.active());
    const auto polls=s.polls;
    reset(Normal,0);
    for(unsigned i=0;i<120;++i){tick();signalFlush();}
    assert(s.polls==polls && !notices && !blocks && !pauses);
    enter(p);
    unsigned totalUs=0,scheduled=0,late=0,events=0;
    const auto base=s.flips;
    unsigned first=0;
    for(unsigned i=0;i<hz;++i) {
        const auto old=callbacks;
        done=ring.tail++;
        assert(!ready(0));
        signalFlush();
        assert(!ready(ring.tail) && callbacks==old+1 && s.posts==i);
        ++done;
        signalFlush();
        assert(ready(ring.tail) && callbacks==old+2);
        signalFlush();
        assert(callbacks==old+2);
        // Sweep release phase within the millisecond. Independently vary
        // the submission start relative to this nominal frame boundary.
        const unsigned delay=100+(i%9)*100+(i%4)*1000;
        const uint64_t boundary=uint64_t(i+1)*1000000/hz;
        const auto start=boundary-(500+(i*137)%4100);
        reset(Normal,delay);
        if(contention)assert(gaokun_scan_gate(true,false));
        tracking=true;
        assert(submit()==1);
        tracking=false;
        assert(!queued && !p.timingGate && s.posts==i+1 && s.flips==base+i);
        assert(nowUs==(contention?(BASELINE?(delay+999)/1000*1000:delay):0));
        assert(notices==unsigned(contention && !BASELINE) && !empty);
        scheduled+=blocks+pauses;
        events+=notices;
        totalUs+=nowUs;
        if(!i)first=nowUs;
        late+=start+nowUs>boundary;
        latch(p);
    }
    assert(s.flips==base+hz && gaokun_live_return(true));
    std::printf("%s %uHz contend=%d frames=%u first_us=%u total_us=%u sleeps=%u notices=%u late=%u idle_polls=0\n",
        BASELINE?"base":"patched",hz,contention,hz,first,totalUs,scheduled,events,late);
}
void boundaries(Mode how) {
    LivePanel p;
    enter(p);
    reset(how,200);
    assert(gaokun_scan_gate(true,false));
    tracking=true;
    int result=submit();
    tracking=false;
    if(how==NoRelease) {
        assert(result==-1 && !p.ubwcScan.posts && p.timingGate && p.held==LivePanel::Owned);
        assert(pauses+timeouts==32 && nowUs==32000 && !queued);
        releaseOwner();
        assert(!notices && !empty);
    } else {
        assert(result==1 && !p.timingGate && !queued);
        if(!BASELINE) {
            if(how==BeforeQueue || how==InQueue)assert(cancels==1 && !blocks && !pauses);
            if(how==Reject || how==Nonsleep)assert(pauses==1 && !blocks && !notices);
            if(how==Spurious)assert(blocks==2 && nowUs==200);
        }
        latch(p);
    }
    assert(gaokun_live_return(false));
}
#include "gwake_edges.inc"
int main() {
    native_adreno_register_display_wake(callback,nullptr);
    for(unsigned hz:{60u,120u})for(bool contend:{false,true})frames(hz,contend);
    for(auto how:{BeforeQueue,InQueue,Reject,NoRelease,Nonsleep,Spurious})boundaries(how);
    const auto before=restartRace(BeforeDemand), rejected=restartRace(ReleaseOnReject);
    const auto reclaimed=restartRace(ReclaimOnReject);
    assert(reclaimed==1);
    const bool expected=before==BASELINE && rejected==BASELINE;
    std::fprintf(expected?stdout:stderr,"released pauses: before-demand=%u on-reject=%u reclaimed=%u\n",
                 before,rejected,reclaimed);
    assert(expected);
    firstFlip(false);
    firstFlip(true);
    delayBounds();
    native_adreno_register_display_wake(nullptr,nullptr);
    std::puts("registration, refusal, expiry, non-sleepable and spurious wake checks passed");
}
