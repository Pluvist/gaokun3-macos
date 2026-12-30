// SPDX-License-Identifier: BSD-2-Clause-Patent
// Built by ubwc_resume_cycle.py. Drive all entries and flips through convert().
#include <algorithm>
#include <atomic>
#include <cstdio>
#include <thread>
#include <vector>
#include "GaokunDpuUbwcRot.h"
#include "GaokunA690Pm4.h"
#include "GaokunPanelBlit.h"
namespace packed=gaokun::packed;
namespace ubwc4=gaokun::ubwc4;
namespace dpu_ubwc_rot=gaokun::dpu_ubwc_rot;
namespace nm { namespace blit=gaokun::nm::blit; }
#include "adapters.inc"
struct TrialBus { template<class T> TrialBus(T &,unsigned) { unexpected(); } };

namespace gkproof { uint64_t activeEnd=sharedEnd; }
namespace gkcache { bool rotationPending() { return false; } }
bool gaokun_descriptor_isolated() { assert(hw.locked); return true; }
extern "C" void gaokun_release_scan(uint32_t);
uint32_t gk_display_submit;
bool gaokun_wait_rotation(uint32_t *,uint32_t,uint32_t);
void gaokun_rotation_wake(uint32_t *);

// The command slot advances on successful conversions. A new DPU generation,
// independently, must always start on physical page 1 (logical scan slot 0).
struct Job {
    bool armed=true,paired=true,coherent=false,pack565=false,input8=false;
    bool expectedRotation=false;
    unsigned expectedPage=0;
    unsigned slot=0,seq=0,a2d=0,base=0;
    uint64_t scanTarget=0,pages[nm::live::inputBytes/nm::live::page]{};
    struct {
        uint32_t words[256]{};
        void *mapping() { return words; }
    } ro;
    uint64_t targetAt(unsigned index) const { return nm::blit::marker(index); }
    unsigned issue(...) { return unexpected(); }
    template<class F> unsigned issueWith(VM &,Ring &,unsigned fence,uint64_t va,uint64_t h,F encode) {
        using namespace gaokun::a690;
        assert(hw.locked && !hw.pinned && armed && fence==hw.tail && va==gkproof::frameBase);
        assert(pack565 && scanTarget==dpu_ubwc_rot::fullUbwcGpuVa(expectedPage));
        // Check the copied IB, not just the bookkeeping in scanTarget. On wake
        // the destination follows the DPU page but the stamp follows job.slot.
        std::fill_n(ro.words,256,0U);
        const unsigned n=encode();
        assert(n>=5 && n<=256);
        const auto *ib=ro.words;
        auto address=[&](unsigned offset) {
            const auto header=pm4Type4Header(offset,2);
            const auto *at=std::find(ib,ib+n,header);
            assert(ib+n-at>=3 && std::find(at+1,ib+n,header)==ib+n);
            return uint64_t(at[1]) | (uint64_t(at[2])<<32);
        };
        const auto flagVa=dpu_ubwc_rot::fullUbwcGpuVa(expectedPage);
        assert(address(0xb4c2)==va && address(0x8c20)==flagVa);
        assert(address(0x8c18)==flagVa+ubwc4::scanoutLayout(expectedRotation).pixelOffset);
        assert(ib[n-5]==pm4Type7Header(kCpEventWrite,4) && ib[n-4]==kEventCacheFlushTs);
        assert((uint64_t(ib[n-3]) | (uint64_t(ib[n-2])<<32))==nm::blit::marker(slot));
        assert(ib[n-1]==fence+1);
        hw.pinned=h;
        hw.submitted=seq=++hw.tail;
        hw.due=hw.now+hw.delay;
        ++hw.issues;
        armed=false;
        return 0;
    }
    uint32_t *acquire(bool parallel) {
        assert(!parallel && !hw.locked && !hw.pinned && !armed && hw.expectedCompletion(seq));
        ++hw.checks;
        return hw.guard && hw.marker==seq ? output : nullptr;
    }
};

// Pause only the host sampler between the production poll and releaseLease.
std::atomic<bool> freeze{},paused{};
std::thread sampler;
unsigned wakes;
struct LivePanel {
    Job job;
    int clock=0;
    unsigned trialState=0,trialMdss=0,init[2]{};
    struct { unsigned ib[256]{}; } trialCmd;
    struct Bus : MockDpuBus {
        bool rotateInDpu=true;
        unsigned flushes=0;
        void write(uint32_t off,uint32_t value) {
            using namespace GaokunDpuProbe;
            if(off==kCtlBase+kCtlFlushRegOff) {
                assert(!hw.pinned && !hw.locked);
                ++flushes;
            }
            MockDpuBus::write(off,value);
        }
        bool mayWait() const { return true; }
        bool open() const { return true; }
        void snapshotOldMeta() {}
    } bus;
    Bus &fullUbwcBus=bus;
    MockMdssBus mdss;
    packed::Scanout<Bus> scan{bus};
    struct Observed : dpu_ubwc_rot::Scanout<MockMdssBus,Bus,false> {
        using Scanout::Scanout;
        bool pollPending() const {
            const bool pending=Scanout::pollPending();
            if(freeze) {
                paused=true;
                while(freeze)std::this_thread::yield();
            }
            return pending;
        }
    } ubwcScan{mdss,bus};
    void endTrial(ubwc_trial::Result) { unexpected(); }
    bool openFullUbwcMdss() { return true; }
    void sampleUbwcBuf(unsigned page) { assert(page==1); }
    bool initUbwcFlags(unsigned page) {
        assert(page<2 && !ubwcFlagsInit[page] && !hw.pinned);
        assert(page==1 ? !ubwcScan.active() : ubwcScan.active() && ubwcScan.activeSlot()==0);
        ++init[page];
        return ubwcFlagsInit[page]=true;
    }
#include "members.inc"
};
#include "entry.inc"

bool gaokun_wait_rotation(uint32_t *key,uint32_t state,uint32_t us) {
    assert(paused && freeze && key==&livePanel->held && us==1000);
    assert(state==LivePanel::PollWaiter && livePanel->get(*key)==state);
    freeze=false;
    sampler.join();
    return true;
}
void gaokun_rotation_wake(uint32_t *key) {
    assert(key==&livePanel->held && livePanel->get(*key)==LivePanel::Posted);
    ++wakes;
}
void poll() { assert(!gaokun_scan_gate(false,false)); }

struct Cycle {
    Platform platform;
    Ring ring;
    Desktop desktop{&platform,&ring,{},{}};
    LivePanel p;
    LivePanel::Observed &s=p.ubwcScan;
    bool reverse;
    unsigned accepted=0,entries=0,latched=0;
    Cycle(bool reverse,bool rotate):reverse(reverse) {
        hw=Hardware{};
        published=&desktop;
        livePanel=&p;
        p.frames=8;
        p.delivered[0]=p.delivered[1]=4;
        p.split=p.asyncFlip=p.flipRequested=p.ubwcScanRequested=p.orderedScan=true;
        p.job.expectedRotation=p.bus.rotateInDpu=rotate;
    }
    int submit(unsigned page,unsigned delay=5) {
        p.job.expectedPage=page;
        hw.delay=delay;
        return gaokun_live_present(output,sizeof(output),6400,source,nm::live::inputBytes,
                                   nm::live::pitch,lut,hw.tail,nullptr,nullptr,nullptr,nullptr);
    }
    void check() {
        assert(p.frames==8+accepted && p.job.slot==(accepted&1));
        assert(p.delivered[0]==4+(accepted+1)/2 && p.delivered[1]==4+accepted/2);
        assert(s.entries==entries && s.posts==accepted-entries && s.flips==latched);
        assert(p.bus.flushes==accepted+s.restores);
        assert(!hw.locked && p.init[1]==1 && p.init[0]==entries);
    }
    void send(unsigned logical) {
        using namespace GaokunDpuProbe;
        const bool first=!s.active();
        const unsigned issues=hw.issues;
        assert(!first || logical==0);
        assert(submit(1-logical)==1 && hw.issues==issues+1);
        ++accepted;
        if(first) { ++entries; ++latched; }
        assert(p.scanOnline && !p.ubwcFailed && !p.stop && !p.lateFence && p.job.armed);
        assert(s.active() && s.held()==!first && s.pollPending()==!first);
        assert(p.held==(first?LivePanel::Idle:LivePanel::Posted));
        assert(s.activeSlot()==(first?0:1-logical) && p.ubwcNextSlot==1-logical);
        const auto surface=dpu_ubwc_rot::fullUbwcSurface(1-logical,p.bus.rotateInDpu);
        for(unsigned base:{kVigBase,kVigBase+kSsppStride}) {
            assert(p.bus.read(base+kSsppSrc0AddrOff)==surface.pixelIova);
            assert(p.bus.read(base+dpu_ubwc_rot::kSsppSrc2AddrOff)==surface.flagIova);
        }
        check();
    }
    uint32_t &lag() {
        using namespace GaokunDpuProbe;
        return p.bus.regs[((reverse?kIntf1Base:kIntf2Base)+kIntfFrameCntOff)/4];
    }
    void race(bool retry=true) {
        const auto start=p.bus.us();
        const auto before=p.bus.regs;
        const auto prior=wakes;
        paused=false;
        freeze=true;
        sampler=std::thread(poll);
        while(!paused)std::this_thread::yield();
        assert(!gaokun_live_return(false) && !sampler.joinable() && wakes==prior+1);
        assert(p.bus.us()-start==40000 && p.bus.regs==before);
        assert(s.held() && s.active() && s.pollPending()==retry && p.scanOnline==retry);
        assert(p.held==(retry?LivePanel::Posted:LivePanel::Idle));
        assert(s.lastError()==(retry?dpu_ubwc_rot::Error::None:dpu_ubwc_rot::Error::LatchTimeout));
        check();
    }
    void split(unsigned slot) {
        send(slot);
        p.bus.pause();
        --lag();
        p.bus.advanceFramesOnPause=false;
        race();
        assert(s.activeSlot()==1-slot && p.ubwcNextSlot==1-slot);
    }
    void sync() {
        ++lag();
        p.bus.advanceFramesOnPause=true;
    }
    void blank(bool failed=false) {
        assert(gaokun_live_return(false) && !s.held() && !s.active() && s.activeSlot()==2);
        assert(!p.scanOnline && p.held==LivePanel::Idle && p.ubwcFailed==failed);
        assert(!p.ubwcFlagsInit[0] && p.ubwcFlagsInit[1] && s.restores==entries && p.scan.cpu==entries);
        check();
    }
    void capture(unsigned target) {
        assert(gaokun_live_take());
        gk_display_submit=target;
        gaokun_capture_scan(target);
        gaokun_live_drop();
    }
    void miss(unsigned page) {
        const auto before=hw.now;
        const auto retires=hw.retires;
        const unsigned seq=hw.tail+1;
        assert(submit(page,LivePanel::waitBudget+1)==-1);
        assert(hw.now-before==LivePanel::waitBudget && p.stop==5 && p.lateFence==seq);
        assert(!p.job.armed && p.pendingHandle==hw.pinned && hw.pinned && hw.submitted==seq);
        assert(!p.scanFence.active() && !s.held() && p.held==LivePanel::Posted);
        poll();
        assert(!gaokun_live_return(false) && p.held==LivePanel::Posted && hw.pinned);
        assert(hw.retires==retires && hw.checks==retires && hw.issues==retires+1);
        check();
        ++hw.now;
        ++hw.tail; // A different producer has already queued behind the late write.
    }
    void resumed(unsigned count) {
        assert(!p.lateFence && !p.pendingHandle && !hw.pinned && !p.stop && p.job.armed);
        assert(p.lateRetired==count && p.lateResumed==count && p.lateCount==count);
        assert(hw.issues==hw.retires && hw.issues==hw.checks && hw.issues==accepted+count);
        assert(p.held==LivePanel::Idle && !s.held());
        check();
    }
};

// The first retry leaves a post. Retire it in acquireFlagIova, miss the CP
// deadline on the opposite page, and start a new scan generation after blank.
void recover(bool reverse,bool rotate,bool join) {
    Cycle c(reverse,rotate);
    auto &p=c.p;
    auto &s=c.s;
    c.send(0);
    c.split(1);
    const auto old=hw.tail;
    c.capture(old);
    assert(p.scanFence.active()==old);
    gaokun_release_scan(old);
    c.capture(++hw.tail);
    gaokun_release_scan(old); // delayed guard from the cancelled capture
    assert(p.scanFence.active()==hw.tail);
    c.sync();
    ++c.latched;
    c.miss(1);
    assert(s.activeSlot()==1 && !p.ubwcNextSlot && !s.restores);
    if(join) {
        assert(gaokun_live_take());
        const auto handle=hw.pinned;
        gaokun_live_before_unmap(&c.desktop.vm,handle+1);
        assert(hw.pinned==handle);
        gaokun_live_before_unmap(&c.desktop.vm,handle);
        gaokun_live_before_unmap(&c.desktop.vm,handle);
        gaokun_live_drop();
        assert(!hw.pinned && p.joined==1 && p.stop==5 && !p.job.armed);
    }
    poll();
    poll();
    c.resumed(1);
    assert(s.activeSlot()==1 && !p.ubwcNextSlot);
    c.split(0);
    c.sync();
    ++c.latched;
    c.blank();
    // An odd number of prior frames separates command and scan slot indices.
    assert(p.job.slot==1 && p.ubwcNextSlot==1);
    c.capture(hw.tail);
    assert(!p.scanFence.active());
    c.miss(1);
    assert(!s.active() && !p.ubwcFlagsInit[0]);
    poll();
    c.resumed(2);
    c.send(0);
    assert(!p.job.slot && p.ubwcNextSlot==1);
    c.split(1);
    c.sync();
    ++c.latched;
    poll();
    c.resumed(2);
    assert(s.activeSlot()==1);
    c.blank();
}

// The next producer has completed by the time a second blank arrives.
// An advanced CP cursor can retire the import, but cannot prove that the
// command-slot marker was written. No further swap is guaranteed.
void blankAfterMiss(bool reverse,bool rotate,bool stale) {
    Cycle c(reverse,rotate);
    auto &p=c.p;
    auto &s=c.s;
    c.send(0);
    hw.front=hw.marker; // Last completed command on slot 0.
    c.split(1);
    c.sync();
    ++c.latched;
    c.miss(1);
    assert(!p.job.slot && s.activeSlot()==1 && !p.ubwcNextSlot);
    hw.reportTail=true;
    hw.staleMarker=stale;
    if(stale) {
        assert(!gaokun_live_return(false));
        assert(p.stop==8 && p.lateFence==hw.submitted && !p.job.armed && !p.lateResumed);
        assert(hw.seen==hw.tail && hw.marker==hw.front && hw.marker!=hw.submitted);
        assert(!p.pendingHandle && !hw.pinned && p.lateRetired==1);
        assert(s.active() && !s.held() && s.activeSlot()==1 && !p.ubwcNextSlot);
        assert(p.held==LivePanel::Idle && !p.scan.cpu && !s.restores);
        c.capture(hw.tail);
        poll();
        assert(!p.scanFence.active() && !gaokun_live_return(false) && c.submit(1)==-1);
        assert(hw.issues==3 && hw.retires==3 && hw.checks==3 && !s.restores && !p.scan.cpu);
        c.check();
        return;
    }
    c.blank(); // resumeLate and linear restore without an intervening poll
    assert(hw.seen==hw.tail && hw.marker==hw.submitted && hw.marker!=hw.seen);
    c.resumed(1);
    hw.reportTail=false;
    c.send(0);
    c.blank();
}

int main() {
    for(bool reverse:{false,true})for(bool rotate:{false,true}) {
        for(bool join:{false,true})recover(reverse,rotate,join);
        for(bool stale:{false,true})blankAfterMiss(reverse,rotate,stale);
        Cycle c(reverse,rotate);
        c.send(0);
        c.split(1);
        c.sync();
        ++c.latched;
        c.blank();
        c.send(0);
        c.split(1);
        c.race(false);
        c.sync();
        c.blank(true);
        const auto issues=hw.issues;
        assert(!c.submit(1));
        assert(hw.issues==issues && !c.s.active() && c.p.ubwcFailed);
        c.check();
    }
    std::puts("UBWC resume PASS: 8 recovery cycles, 8 advanced cursors (4 stale), "
              "24 CP misses, 4 sticky latch timeouts");
}
