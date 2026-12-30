// SPDX-License-Identifier: BSD-2-Clause-Patent
// Real dual-link DPU state machine, mocked bus and GPU conversion. A wake
// only schedules the next fence query. It cannot authorize the conversion.
#include <atomic>
#include <vector>
#include "GaokunDpuUbwcRot.h"
#include "scale.inc"
namespace transition {
using namespace gaokun;
#include "buses.inc"
unsigned target,callbacks,conversions,delays;
void contend(uint32_t fence) {
    assert(fence==target && fence==done && fence==ring.tail);
    reset(Immediate,nowUs+16667);
    assert(retake() && !gaokun_scan_waiter && tries==1);
    {
        std::lock_guard<std::mutex> guard(mutex);
        resume=true;
    }
    cv.notify_all();
    for(auto &t:submitters)t.join();
    assert(!registered && !empty && wakes==(BASELINE?0u:1u));
    delays+=spare==0;
    ++conversions;
}
#include "display.inc"

void callback(void *ctx) {
    assert(irqLock.held && ctx==&callbacks);
    ++callbacks;
}
bool ready(unsigned captured) {
    uint32_t issued=0,retired=0,detail[3]{};
    assert(gaokun_display_query(captured,&issued,&retired,detail));
    assert(issued==target && detail[2]==2 && retired<=target);
    if(retired==target) {
        native_adreno_disarm_display_watch();
        return true;
    }
    native_adreno_arm_display_watch(0,0,target,false);
    return false;
}
void enter(LivePanel &p) {
    using namespace dpu_ubwc_rot;
    const SurfaceDesc slots[]={fullUbwcSurface(1,true),fullUbwcSurface(0,true)};
    auto &s=p.ubwcScan;
    assert(s.preflight(16,true) && s.enter(slots,2,Orientation::ClockwiseMac));
    assert(s.activeSlot()==0 && s.active() && !s.held());
    p.nextSlot=1;
}
void tick() {assert(!gaokun_scan_gate(false,false));}

void check() {
    native_adreno_register_display_wake(callback,&callbacks);
    for(bool resize:{false,true}) {
        LivePanel p;
        livePanel=&p;
        enter(p);
        auto &s=p.ubwcScan;
        const unsigned before=conversions,oldDelay=delays,oldCallbacks=callbacks;
        target=ring.tail=resize?83:41;
        done=target;
        assert(ready(0) && submit()==1 && s.posts==1 && s.held() && s.flips==1);
        tick();
        assert(s.held() && s.flips==1); // final frame still flushing
        if(resize) {
            // A 2x source is routed through the linear fallback. Drain the
            // pending latch under the exclusive timing lease before restoring.
            const uint32_t large[]={0,0,5120,3200},native[]={0,0,2560,1600};
            assert(gkpanel::ratio(large,native,2560,1600)==2);
            assert(gaokun_scan_gate(true,false) && !s.held() && s.flips==2);
            assert(!gaokun_live_return(false) && s.active() && !s.restores);
            assert(gaokun_scan_gate(true,true));
            assert(gaokun_live_return(false) && s.restores==1);
            assert(gkpanel::ratio(native,native,2560,1600)==1);
        } else {
            // The last post precedes blanking. One link advancing cannot
            // release either page. No additional producer follows this one.
            p.bus.pause();
            using namespace GaokunDpuProbe;
            auto &slave=p.bus.regs[(kIntf2Base+kIntfFrameCntOff)/4];
            --slave;
            tick();
            assert(s.held() && s.activeSlot()==0 && s.flips==1);
            ++slave;
            tick();
            assert(!s.held() && s.activeSlot()==1 && s.flips==2);
            assert(gaokun_live_return(false) && s.restores==1);
        }
        assert(!s.active() && !s.held() && !p.ubwcFlagsInit[0] && p.ubwcFlagsInit[1]);
        const unsigned finalFlips=s.flips-1;
        const auto polls=s.polls;
        for(unsigned i=0;i<120;++i)tick();
        const unsigned idlePolls=s.polls-polls;
        assert(!idlePolls && s.posts==1 && s.flips==2 && conversions==before+1);
        // A new producer remains in flight while an unrelated flush arrives.
        ring.tail=++target;
        assert(!ready(0));
        signalFlush();
        assert(callbacks==oldCallbacks+1 && !ready(target));
        assert(conversions==before+1 && !s.active() && s.posts==1);
        const unsigned premature=conversions-before-1;
        done=target;
        signalFlush();
        assert(callbacks==oldCallbacks+2 && ready(target));
        enter(p);
        const unsigned initial=s.flips;
        assert(submit()==1 && s.posts==2 && s.held() && s.flips==initial);
        p.bus.pause();
        tick();
        assert(!s.held() && s.activeSlot()==1 && s.flips==initial+1);
        signalFlush();
        tick();
        assert(callbacks==oldCallbacks+2 && conversions==before+2 && s.posts==2);
        assert(!p.gateSkips && !s.ubwcErrors && !p.stop && s.flips==initial+1);
        const unsigned redrawFlips=s.flips-initial;
        assert(gaokun_live_return(true) && s.restores==2 && !s.active());
        std::printf("%s %s final=%u redraw=%u idle_polls=%u premature=%u posts=%u "
                    "restores=%u budget_timeouts=%u/2\n",BASELINE?"base":"patched",
                    resize?"2x-to-native":"blank-resume",finalFlips,redrawFlips,idlePolls,
                    premature,s.posts,s.restores,delays-oldDelay);
        livePanel=nullptr;
    }
    native_adreno_register_display_wake(nullptr,nullptr);
    assert(captures==2 && conversions==4 && delays==(BASELINE?4u:0u));
}
} // namespace transition
