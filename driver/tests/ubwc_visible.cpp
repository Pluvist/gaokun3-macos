// SPDX-License-Identifier: BSD-2-Clause-Patent
// The producer arrives during a real waitOutside lock drop. The host models
// ring progress, the family callback sink and DPU registers, not panel pixels.
#include "GaokunScanout.h"
#include "GaokunFence.h"
#include "fixture.inc"

// Feed the same simulated FIFO cursor to the display query and the CP waiter.
// The real query decides whether a first poll or a retry can reserve a turn.
namespace display {
struct QueryRing {
    bool poisoned() const {return false;}
    unsigned lastSubmitted() const {assert(hw.locked);return hw.tail;}
    int fenceValue(uint32_t *seen) const {assert(hw.locked);*seen=hw.seen;return 0;}
} fifo;
struct { unsigned published=1,lock=0; QueryRing *ring=&fifo,*submit=&fifo,*vm=&fifo; } g;
bool IOLockTryLock(unsigned) {return gaokun_live_take();}
void IOLockUnlock(unsigned) {gaokun_live_drop();}
uint32_t gk_query[4],gk_fast_query[5],gk_fast_enabled;
GaokunFenceWindow gkWindow{};
#include "query.inc"

bool ready(unsigned target) {
    uint32_t issued=0,done=0,detail[3]{};
    assert(gaokun_display_query(target,&issued,&done,detail));
    assert(!hw.locked && issued==hw.tail && done==hw.seen && detail[2]==2);
    return done>=(target?target:issued);
}
unsigned queue(unsigned old) {
    assert(!hw.pinned && hw.seen==hw.tail && !livePanel->scanFence.active());
    assert(ready(0) && !livePanel->scanFence.active()); // already complete
    gk_display_submit=++hw.tail;
    assert(ready(old) && !livePanel->scanFence.active()); // stale IRQ
    assert(!ready(0) && livePanel->scanFence.active()==hw.tail);
    gaokun_release_scan(old); // earlier guard after a fresh capture
    assert(!ready(hw.tail) && livePanel->scanFence.active()==hw.tail);
    return hw.tail;
}
void complete(unsigned producer) {
    assert(hw.seen<producer && producer==hw.tail && !hw.pinned);
    hw.seen=producer;
    assert(ready(producer) && livePanel->scanFence.active()==producer);
}
}

enum class Arrival { None, CompleteBoth, Late };
static Arrival arrival;
static unsigned overlaps, drops, rejected, staleReads;
bool gaokun_wait_slice(std::nullptr_t,unsigned,unsigned,unsigned *) {
    assert(!hw.locked && hw.pinned && hw.submitted==hw.tail);
    if(arrival==Arrival::None)return false;
    const auto event=arrival;
    arrival=Arrival::None;
    ++overlaps;
    auto &p=*livePanel;
    assert(!p.scanFence.active() && p.held==LivePanel::Owned);
    const auto front=p.ubwcScan.activeSlot();
    const auto flips=p.ubwcScan.flips;
    assert(gaokun_live_take());
    gk_display_submit=++hw.tail;
    gaokun_live_drop();
    poll(); // A queued sampler callback cannot take the presenter's lease.
    assert(p.ubwcScan.activeSlot()==front && p.ubwcScan.flips==flips);
    if(event==Arrival::Late)return false;
    hw.now=hw.due;
    hw.reportTail=true;
    return true;
}

// Compile the display's actual negative-result exit and reservation guard.
// No family completion is synthesized by the sampler or the mock ring.
struct Completion {
    GaokunScanout gkScanout{};
    unsigned expected, target, ticket;
    bool traced=false, released=false, observed=false, finished=false;
    bool transferred=false;
    void gaokun_frame_trace_copy(bool copy,bool checked,unsigned fence,uint64_t) {
        assert(!copy && checked && fence==target && gkScanout.reading && !traced);
        traced=true;
    }
    void native_legacy_transfer_observed(int status,unsigned request,unsigned bytes) {
        assert(!status && !bytes && request==expected && transferred && released && !observed);
        observed=true;
    }
    uint64_t mach_absolute_time() {return hw.now;}
    void finishTransfer(unsigned request,bool force,uint64_t now) {
        assert(request==expected && !force && now==hw.now && observed && !finished);
        assert(livePanel->scanFence.active()==ticket);
        finished=true;
        ++drops;
    }
    void run(Cycle &c,unsigned request,unsigned delay) {
        const unsigned gateTarget=target,gateSubmit=GaokunScanout::issued();
        const bool producerChecked=true;
        const auto before=hw.now;
        const unsigned copySubmit=gkScanout.begin(source);
        constexpr int kIOReturnSuccess=0;

#include "guard.inc"
        const auto liveResult=c.submit(1-c.p.ubwcNextSlot,delay);
        assert(liveResult==-1);
        auto *source=::source;
#define OSSafeReleaseNULL(obj) do {assert(obj && traced && !released && !gkScanout.reading); \
                                    obj=nullptr; released=true;} while(0)
#include "discard.inc"
#undef OSSafeReleaseNULL
        unexpected();
    }
    void discard(Cycle &c,unsigned delay=5) {
        target=hw.tail;
        expected=0x10000u+drops; // family request identity is independent of the fence
        ticket=hw.mapped?0:target; // a source miss has no queued rotation to release it
        assert(expected!=target && display::ready(target));
        run(c,expected,delay);
        assert(finished && !gkScanout.gated && !gkScanout.reading && !c.p.scanFence.active());
    }
};

// Both frame counters have moved, but one pipe still reads the prior page.
// Keep the post outstanding until the pixel and metadata addresses agree.
static void stalePipe(Cycle &c,unsigned front,bool metadata) {
    using namespace GaokunDpuProbe;
    const auto old=dpu_ubwc_rot::fullUbwcSurface(1-front,c.p.bus.rotateInDpu);
    const auto base=kVigBase+(c.reverse?kSsppStride:0);
    const auto off=metadata?dpu_ubwc_rot::kSsppSrc2AddrOff:kSsppSrc0AddrOff;
    auto &reg=c.p.bus.regs[(base+off)/4];
    const auto queued=reg;
    reg=metadata?old.flagIova:old.pixelIova;
    assert(queued!=reg);
    poll();
    assert(c.s.activeSlot()==front && c.s.held() && c.s.flips==c.latched);
    assert(c.s.pollPending() && c.p.held==LivePanel::Posted && !c.s.restores && !c.p.scan.cpu);
    reg=queued;
    ++staleReads;
}

static void burst(bool reverse,bool rotate) {
    Cycle c(reverse,rotate);
    auto &p=c.p;
    auto &s=c.s;
    c.send(0);
    unsigned visible=hw.marker,late=0;
    unsigned pageMarker[2]{0,visible};
    auto producer=display::queue(hw.tail-1);
    for(unsigned i=0;i<64;++i) {
        const unsigned front=s.activeSlot();
        assert(pageMarker[1-front]==visible);
        display::complete(producer);
        const auto priorFlushes=p.bus.flushes;
        const auto priorSlot=p.job.slot;
        if(i%4==0) {
            arrival=Arrival::Late;
            Completion{}.discard(c,LivePanel::waitBudget+1);
            assert(p.lateFence==producer+1 && hw.tail==producer+2 && hw.pinned);
            assert(!p.scanFence.active() && !gaokun_live_return(false));
            // The producer queued behind this DMA cannot be presented yet.
            assert(!display::ready(0) && !display::ready(hw.tail) && !p.scanFence.active());
            assert(hw.pinned && !p.job.armed);
            ++hw.now;
            hw.reportTail=true;
            poll();
            poll();
            hw.reportTail=false;
            c.resumed(++late);
            assert(hw.marker==producer+1 && hw.seen==producer+2);
            assert(s.activeSlot()==front && p.bus.flushes==priorFlushes && p.job.slot==priorSlot);
            assert(!s.restores && !p.scan.cpu && !s.held());
            assert(display::ready(hw.tail) && !p.scanFence.active());
        }
        const auto target=hw.tail;
        assert(p.scanFence.active()==(i%4==0?0:target));
        arrival=Arrival::CompleteBoth;
        c.send(1-front);
        assert(arrival==Arrival::None && hw.marker==target+1 && hw.seen==target+2);
        assert(!p.scanFence.active() && p.bus.flushes==priorFlushes+1);
        hw.reportTail=false;
        // The fixture checked the encoded physical page and both VIGs.
        pageMarker[p.job.expectedPage]=hw.marker;
        producer=display::queue(target);
        poll();
        c.p.bus.pause();
        --c.lag();
        poll();
        poll();
        assert(s.activeSlot()==front && s.held() && s.flips==c.latched);
        assert(pageMarker[1-s.activeSlot()]==visible && !s.restores && !p.scan.cpu);
        c.sync();
        stalePipe(c,front,i&1);
        if(i%4==0) {
            // The next conversion drains the old post but loses its own
            // mapping before issue. Only its display guard can drop the ticket.
            display::complete(producer);
            const auto issues=hw.issues,misses=p.missVm;
            hw.mapped=false;
            Completion{}.discard(c);
            hw.mapped=true;
            assert(hw.issues==issues && p.missVm==misses+1 && !p.stop && !p.ubwcFailed);
            assert(p.bus.flushes==priorFlushes+1 && !s.restores && !p.scan.cpu);
            producer=display::queue(producer);
            ++rejected;
        } else poll();
        ++c.latched;
        poll(); // repeated callback must not retire twice
        assert(!s.held() && s.activeSlot()==1-front && p.held==LivePanel::Idle);
        visible=target+1;
        assert(pageMarker[1-s.activeSlot()]==visible);
        c.check();
    }
    gaokun_release_scan(producer);
    assert(!p.scanFence.active());
    assert(p.advanced==64 && late==16);
    c.blank();
}

int main() {
    for(bool reverse:{false,true})for(bool rotate:{false,true})burst(reverse,rotate);
    assert(overlaps==320 && drops==128 && rejected==64 && staleReads==256);
    std::printf("UBWC visible PASS: overlaps=%u split latches=256 late=64 discard callbacks=%u "
                "guard releases=%u stale reads=%u\n",overlaps,drops,rejected,staleReads);
}
