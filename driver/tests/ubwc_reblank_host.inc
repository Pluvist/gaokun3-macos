// SPDX-License-Identifier: BSD-2-Clause-Patent
// No paired submitters in this schedule.
int parkPair() { assert(false); return 0; }
void registerPair(event_t,unsigned) { assert(false); }
void wakePair(event_t) { assert(false); }

bool blankDuringPoll(LivePanel &p,bool split,bool ready=false,bool catchUp=false) {
    using namespace GaokunDpuProbe;
    auto &s=p.ubwcScan;
    freezeRelease=true;
    expectRepost=split;
    atMarker=releaseMarker=false;
    sampler=std::thread([] { assert(!gaokun_scan_gate(false,false)); });
    while(!atMarker)std::this_thread::yield();
    assert(p.held==LivePanel::Polling && s.activeSlot()==unsigned(ready));
    // A late link can catch up between the poll and the lease transfer.
    if(catchUp)++p.bus.regs[(kIntf2Base+kIntfFrameCntOff)/4];
    const bool blank=gaokun_live_return(false);
    freezeRelease=expectRepost=false;
    assert(!sampler.joinable() && blocks==1 && notices==1 && !queued && !locked);
    return blank;
}

enum class Link { Ready, CaughtUp, Late, Fault };
bool reblank(Link link,unsigned catchAfter=0,unsigned stepUs=500,bool reverse=false) {
    using namespace GaokunDpuProbe;
    using dpu_ubwc_rot::Error;
    LivePanel p;
    reset(p,Follow,0);
    gaokun_live_drop();
    enter(p);
    auto &s=p.ubwcScan;
    assert(gaokun_live_return(false) && !s.active() && s.restores==1);
    enter(p);
    assert(p.takeLease() && s.acquireFlagIova(1) && s.present(1,true,true));
    p.releaseLease();
    assert(s.held() && p.held==LivePanel::Posted);
    if(link==Link::Fault)p.bus.injectVig1UbwcErrOnFlush=1;
    p.bus.pause();
    p.bus.injectVig1UbwcErrOnFlush=0;
    auto &lagging=p.bus.regs[((reverse?kIntf1Base:kIntf2Base)+kIntfFrameCntOff)/4];
    const bool late=link==Link::Late;
    const bool split=late || link==Link::CaughtUp;
    if(split)--lagging;
    p.bus.advanceFramesOnPause=!late;
    p.bus.catchAfter=catchAfter;
    p.bus.stepUs=stepUs;
    const auto start=p.bus.us();
    const bool blank=blankDuringPoll(p,split,link==Link::Ready,link==Link::CaughtUp);
    std::printf("link=%s blank=%u bus_us=%llu held=%u pending=%u err=%u cpu=%u restores=%u\n",
                late?"late":link==Link::Fault?"fault":split?"caught_up":"ready",unsigned(blank),
                (unsigned long long)(p.bus.us()-start),unsigned(s.held()),
                unsigned(s.pollPending()),unsigned(s.lastError()),p.scan.cpu,s.restores);
    if(catchAfter) {
        std::printf("single_blank catch_after=%u step_us=%u serviced=%u\n",
                    catchAfter,stepUs,unsigned(blank));
        return blank && !p.bus.catchAfter && !s.held() && !s.active() &&
               s.restores==2 && p.scan.cpu==2 && !p.ubwcFailed &&
               s.lastError()==Error::None && p.bus.us()-start==(catchAfter+1)*stepUs;
    }
    if(!late) {
        assert(blank && s.restores==2 && p.scan.cpu==2 && !s.held() && !s.active());
        assert(p.ubwcFailed==(link==Link::Fault));
        assert(s.lastError()==(link==Link::Fault?Error::UbwcDecodeErr:Error::None));
        return true;
    }
    assert(!blank && s.active() && s.held() && s.restores==1 && p.scan.cpu==1);
    const bool retryable=s.pollPending() && p.held==LivePanel::Posted &&
                         p.bus.us()-start==std::min(80u*stepUs,50000u) && s.lastError()==Error::None;
    ++lagging;
    p.bus.advanceFramesOnPause=true;
    assert(!gaokun_scan_gate(false,false));
    const bool latched=s.activeSlot()==1 && !s.held();
    assert(gaokun_live_return(false) && s.restores==2 && !s.active());
    assert(p.takeLease());
    const bool reenter=s.preflight(16,true);
    if(reenter) {
        using namespace dpu_ubwc_rot;
        const SurfaceDesc slots[]={fullUbwcSurface(1,true),fullUbwcSurface(0,true)};
        assert(s.enter(slots,2,Orientation::ClockwiseMac));
        assert(s.acquireFlagIova(1) && s.present(1,true,true));
    }
    p.releaseLease();
    if(reenter) {
        p.bus.pause();
        assert(!gaokun_scan_gate(false,false) && !s.held() && s.activeSlot()==1);
        assert(gaokun_live_return(false) && s.restores==3 && p.scan.cpu==3);
    }
    std::printf("after_late_link reverse=%u latched=%u sticky=%u reentry_allowed=%u\n",unsigned(reverse),
                unsigned(latched),unsigned(p.ubwcFailed),unsigned(reenter));
    return retryable && latched && !p.ubwcFailed && reenter;
}

// No single-link retry on faults, uncertain readback, or non-handoff paths.
enum class Veto { NoProgress, TwoAhead, OtherPost, Missing, Invalid, Flush, Crop,
                  Decode, Ordinary, Shutdown };
bool veto(Veto edge) {
    using namespace GaokunDpuProbe;
    using dpu_ubwc_rot::Error;
    LivePanel p;
    reset(p,Follow,0);
    gaokun_live_drop();
    enter(p);
    auto &s=p.ubwcScan;
    assert(p.takeLease() && s.acquireFlagIova(1) && s.present(1,true,true));
    p.releaseLease();
    p.bus.pause();
    p.bus.advanceFramesOnPause=false;
    auto reg=[&](unsigned off)->uint32_t& {return p.bus.regs[off/4];};
    auto &master=reg(kIntf1Base+kIntfFrameCntOff);
    auto &slave=reg(kIntf2Base+kIntfFrameCntOff);
    --slave;
    switch(edge) {
        case Veto::NoProgress: --master; break;
        case Veto::TwoAhead: ++master; break;
        case Veto::OtherPost: ++master; ++slave; break;
        case Veto::Missing: reg(kIntf2Base+kIntfStatusOff)=0; break;
        case Veto::Invalid: slave=UINT32_MAX; break;
        case Veto::Flush: reg(kCtlBase+kCtlFlushRegOff)|=3U; break;
        case Veto::Crop: reg(kVigBase+kSsppSrcXyOff)^=1U; break;
        case Veto::Decode:
            reg(kVigBase+kSsppStride+GaokunDsiProbe::kSsppUbwcErrOff)=1U;
            break;
        case Veto::Ordinary: case Veto::Shutdown: break;
    }
    const auto start=p.bus.us();
    const auto regs=p.bus.regs;
    const bool direct=edge==Veto::Ordinary || edge==Veto::Shutdown;
    const bool ok=direct?gaokun_live_return(edge==Veto::Shutdown):blankDuringPoll(p,true);
    assert(!ok && !s.restores && !p.scan.cpu && s.held() && s.active() && s.activeSlot()==0);
    assert(p.bus.regs==regs && p.stopping==unsigned(edge==Veto::Shutdown));
    const bool pinned=s.lastError()==Error::LatchTimeout && !s.pollPending() &&
                      p.held==LivePanel::Idle && p.bus.us()-start==40000;
    std::printf("veto=%u pinned_timeout=%u\n",unsigned(edge),unsigned(pinned));
    return pinned;
}

// The last timed bracket sees invalid all-ones counters. The master
// wraps before the existing split check takes its own fresh sample.
enum class Tail { Clean, Crop, Decode, MissingSecondary };
bool wrapAtDeadline(Tail tail,bool reposted) {
    using namespace GaokunDpuProbe;
    using dpu_ubwc_rot::Error;
    LivePanel p;
    reset(p,Follow,0);
    gaokun_live_drop();
    enter(p);
    auto &s=p.ubwcScan;
    auto &b=p.bus;
    auto &left=b.regs[(kIntf1Base+kIntfFrameCntOff)/4];
    auto &right=b.regs[(kIntf2Base+kIntfFrameCntOff)/4];
    left=right=UINT32_MAX-1-unsigned(reposted);
    assert(p.takeLease() && s.acquireFlagIova(1) && s.present(1,true,true));
    p.releaseLease();
    b.pause();
    b.advanceFramesOnPause=false;
    if(reposted) {
        // The post has spent its split allowance, but it may still retire
        // at the last dual bracket of a second racing blank.
        --right;
        const auto first=b.us();
        assert(!blankDuringPoll(p,true) && b.us()-first==40000);
        assert(s.pollPending() && s.held() && s.flips==1 && !s.restores && !p.scan.cpu);
        blocks=notices=0; // new waiter, same outstanding post
        ++right;
        b.advanceFramesOnPause=true;
        b.pause();
        b.advanceFramesOnPause=false;
    }
    const auto start=b.us();
    b.edgeAt=start+40000;
    b.edge=[&] {
        assert(left==UINT32_MAX && right==UINT32_MAX && s.held() && s.flips==1);
        b.edgeAt=0;
        ++left;
        // With INTF_2 offline, readScan skips its counter and leaves the
        // sample's secondary at zero. It must not match the wrapped master.
        if(tail==Tail::MissingSecondary) {
            b.regs[(kIntf2Base+kIntfStatusOff)/4]=0;
            return;
        }
        ++right;
        b.advanceFramesOnPause=true;
        if(tail!=Tail::Clean)b.regs[(kVigBase+kSsppSrcXyOff)/4]^=1U;
        if(tail==Tail::Decode)
            b.regs[(kVigBase+kSsppStride+GaokunDsiProbe::kSsppUbwcErrOff)/4]=1U;
    };
    const bool blank=blankDuringPoll(p,true);
    assert(!b.edgeAt && !s.pollPending() && p.held==LivePanel::Idle);
    std::printf("wrap_tail=%u blank=%u flips=%u err=%u elapsed=%llu reposted=%u\n",unsigned(tail),
                unsigned(blank),s.flips,unsigned(s.lastError()),(unsigned long long)(b.us()-start),
                unsigned(reposted));
    if(tail==Tail::MissingSecondary) {
        assert(!left && right==UINT32_MAX && !b.regs[(kIntf2Base+kIntfStatusOff)/4]);
        return !blank && s.flips==1 && s.active() && s.held() && s.activeSlot()==0 &&
               !s.restores && !p.scan.cpu && !p.ubwcFailed && b.us()-start==40000 &&
               s.lastError()==Error::LatchTimeout;
    }
    if(blank) {
        assert(tail==Tail::Clean && s.flips==2 && !s.held() && !s.active());
        return s.restores==1 && p.scan.cpu==1 && !p.ubwcFailed &&
               s.lastError()==Error::None && b.us()-start==40500;
    }
    assert(s.flips==1 && s.held() && s.activeSlot()==0 && !s.restores && !p.scan.cpu);
    assert(b.us()-start==40000 && !left && !right);
    if(tail==Tail::Decode)
        return s.lastError()==Error::UbwcDecodeErr && s.ubwcErrors==1 && s.lastVig1Err==1;
    return tail==Tail::Crop && s.lastError()==Error::LatchTimeout;
}

// Once the racing blank has returned, the next owner takes Posted directly.
// A moving one-frame gap (even across wrap) is never enough to free a page.
void secondReturn(bool shutdown,bool catches) {
    using namespace GaokunDpuProbe;
    using dpu_ubwc_rot::Error;
    LivePanel p;
    reset(p,Follow,0);
    gaokun_live_drop();
    enter(p);
    auto &s=p.ubwcScan;
    auto &b=p.bus;
    auto &left=b.regs[(kIntf1Base+kIntfFrameCntOff)/4];
    auto &right=b.regs[(kIntf2Base+kIntfFrameCntOff)/4];
    left=right=UINT32_MAX-3;
    assert(p.takeLease() && s.acquireFlagIova(1) && s.present(1,true,true));
    p.releaseLease();
    b.pause();
    --right;
    b.advanceFramesOnPause=false;
    assert(!blankDuringPoll(p,true) && s.pollPending());
    b.advanceFramesOnPause=true;
    for(unsigned i=0;i<128;++i) {
        b.pause();
        const auto now=b.us();
        assert(!gaokun_scan_gate(false,false) && b.us()==now && left-right==1U);
        assert(p.held==LivePanel::Posted && s.pollPending() && s.held() && s.activeSlot()==0);
        assert(s.flips==1 && !s.restores && !p.scan.cpu);
    }
    b.advanceFramesOnPause=false;
    b.stepUs=1000;
    b.catchAfter=catches?50:0;
    const auto start=b.us();
    const auto regs=b.regs;
    assert(gaokun_live_return(shutdown)==catches && p.stopping==unsigned(shutdown));
    assert(b.us()-start==(catches?51000u:50000u) && !s.pollPending() && p.held==LivePanel::Idle);
    if(!catches) {
        assert(b.regs==regs && s.held() && s.active() && s.activeSlot()==0);
        assert(s.lastError()==Error::LatchTimeout && !s.restores && !p.scan.cpu);
        ++right;
        b.advanceFramesOnPause=true;
        assert(!gaokun_scan_gate(false,false) && s.held() && s.flips==1);
        assert(gaokun_live_return(shutdown) && s.lastError()==Error::LatchTimeout);
    }
    assert(s.flips==1+unsigned(catches) && s.restores==1 && !s.active() && !s.held());
    assert(p.scan.cpu==unsigned(!shutdown) && p.ubwcFailed==!catches);
    std::printf("second_return shutdown=%u caught=%u sticky=%u\n",unsigned(shutdown),
                unsigned(catches),unsigned(p.ubwcFailed));
}

// A kick does not own a surface or preserve a failed transfer. Drive the
// family-side retry explicitly with a new, complete source. Compare a tiny
// update against a full rotated image, including pixels from prior updates.
#include "GaokunSwapDispatch.h"
#include "GaokunLandscape.h"

enum class Refresh { Ready, NoWait, Split, Timeout };
bool mergedRefresh(Refresh mode,bool irq) {
    using namespace GaokunDpuProbe;
    using dpu_ubwc_rot::Error;
    LivePanel p;
    reset(p,Follow,0);
    gaokun_live_drop();
    enter(p);
    auto &s=p.ubwcScan;
    assert(p.takeLease() && s.acquireFlagIova(1) && s.present(1,true,true));
    p.releaseLease();
    assert(p.held==LivePanel::Posted && s.held());
    constexpr unsigned w=37,h=32,pitch=w+3,out=h+2;
    constexpr uint32_t guard=0xdeadbeefu;
    std::vector<uint32_t> src(pitch*h,guard),dst(out*w,guard);
    for(unsigned y=0;y<h;++y)for(unsigned x=0;x<w;++x)
        src[y*pitch+x]=0xff000000u | (y<<8) | x;
    gkswap::Dispatch dispatch;
    uint64_t stats[gkswap::Count]={1};
    unsigned arms=0,wakes=0,cancels=0,kicks=0,copies=0;
    uint64_t now=1;
    auto post=[&] {
        // swap-dispatch.patch skips the eligibility probe for a pending kick.
        const bool fresh=!dispatch.pending;
        return dispatch.defer(stats,fresh,fresh?now:0,[&]{++arms;return true;},[&]{++wakes;});
    };
    auto kick=[&] {
        ++kicks;
        if(kicks==1 && mode==Refresh::NoWait)denied=3;
        const bool allowed=kicks==1 && mode==Refresh::Split ?
            blankDuringPoll(p,true) : gaokun_live_return(false);
        denied=0;
        if(!allowed)return;
        assert(!s.active() && !s.held() && s.restores==1);
        const auto pixel=[](uint32_t v){return v;};
        assert(gaokunLandscape<uint32_t>(dst.data(),dst.size()*4,out*4,
            src.data(),src.size()*4,pitch*4,w,h,1,pixel));
        ++copies;
    };
    auto service=[&](bool interrupt) {
        return dispatch.service(stats,interrupt,[&]{return now;},[&]{++cancels;},kick);
    };
    // Two opposite corners in separate callbacks, then an arbitrary delay.
    assert(post());
    src[0]=0xff221111u;
    if(!post())return false;
    src[(h-1)*pitch+w-1]=0xff443333u;
    if(!post())return false;
    now+=2000000;
    p.bus.pause();
    auto &right=p.bus.regs[(kIntf2Base+kIntfFrameCntOff)/4];
    if(mode==Refresh::Split || mode==Refresh::Timeout) {
        --right;
        p.bus.advanceFramesOnPause=false;
    }
    const auto regs=p.bus.regs;
    assert(service(irq) && !service(!irq));
    assert(kicks==1 && arms==1 && wakes==1 && cancels==unsigned(irq));
    assert(stats[gkswap::Merged]==2 && stats[gkswap::DelayUs]==2000000);
    assert(!dispatch.pending && !dispatch.running && dispatch.stopped==!irq);
    if(mode!=Refresh::Ready) {
        assert(!copies && !p.scan.cpu && !s.restores && s.active() && s.held());
        assert(regs==p.bus.regs && std::all_of(dst.begin(),dst.end(),[](auto v){return v==guard;}));
        const bool fault=mode==Refresh::Timeout;
        assert(s.lastError()==(fault?Error::LatchTimeout:Error::None));
        assert(s.pollPending()==!fault && p.held==(fault?LivePanel::Idle:LivePanel::Posted));
        if(mode!=Refresh::NoWait)++right;
        p.bus.advanceFramesOnPause=true;
        assert(!gaokun_scan_gate(false,false));
        assert(s.held()==fault && !p.scan.cpu && !s.restores);
        assert(p.held==LivePanel::Idle && s.activeSlot()==unsigned(!fault));
    } else {
        assert(copies==1);
        if(dst[h-1]!=src[0] || dst[(w-1)*out]!=src[(h-1)*pitch+w-1])return false;
    }
    // A fresh source contains all updates, even if the earlier kick failed.
    // The previous CPU mapping has left the kick. Keep its storage alive but
    // poison it so a stale source cannot satisfy the new picture by aliasing.
    auto previous=src;
    src.swap(previous);
    std::fill(previous.begin(),previous.end(),0xabad1deau);
    src[16*pitch+18]=0xff665555u;
    if(post()) {
        if(!irq || !service(true))return false;
    } else {
        if(irq)return false;
        kick(); // timer fallback reverts to inline dispatch
    }
    if(kicks!=2 || copies!=1+unsigned(mode==Refresh::Ready) || dispatch.pending)return false;
    assert(!s.active() && !s.held() && s.restores==1 && p.scan.cpu==copies);
    assert(p.ubwcFailed==(mode==Refresh::Timeout));
    for(unsigned x=0;x<w;++x)for(unsigned j=0;j<out;++j)
        if(dst[x*out+j]!=(j<h?src[(h-1-j)*pitch+x]:guard)) {
            std::printf("rotation mismatch x=%u j=%u value=%08x\n",x,j,dst[x*out+j]);
            return false;
        }
    std::printf("merged_refresh mode=%u irq=%u kicks=%u copies=%u sticky=%u\n",
                unsigned(mode),unsigned(irq),kicks,copies,unsigned(p.ubwcFailed));
    return true;
}

// Lose every sampler tick after a timed-out GPU rotation. The only next
// opportunity to join its fence is a fresh CPU frame, with no scan_gate()
// or unmap in between. The host convert adapter simulates issuing the job.
enum class LateRefresh { Done, Busy, Marker, Stalled };
bool lateRefresh(LateRefresh mode) {
    using namespace nm::live;
    LivePanel p;
    reset(p,Timeout,0);
    enter(p);
    gaokun_live_drop();
    auto &s=p.ubwcScan;
    constexpr uint32_t guard=0xdeadbeefu;
    constexpr unsigned pixels=width*height;
    // PE/COFF cannot request 16 KiB alignment on a static object.
    static uint8_t storage[inputBytes+page-1]{};
    const auto *rgba=storage+((-uintptr_t(storage))&(page-1));
    const uint8_t lut[1]={}; // The host converter does not read pixel data.
    std::vector<uint32_t> dst(pixels+4,guard);
    p.deferNext=true;
    dropDelay=LivePanel::waitBudget;
    const auto start=tick;
    assert(gaokun_live_present(dst.data()+2,bgraBytes,height*4,rgba,inputBytes,
                               pitch,lut,42,nullptr,nullptr,nullptr,nullptr)==-1);
    assert(tick-start==LivePanel::waitBudget && !blocks && !locked && !queued);
    assert(p.lateFence==43 && p.stop==5 && !p.job.armed && p.pendingHandle==7);
    assert(p.held==LivePanel::Posted && !s.posts && s.active() && !s.restores);
    const auto regs=p.bus.regs;
    // The render queue has advanced but neither elapsed time nor a fresh
    // family kick proves DMA retirement. No CPU access on this attempt.
    ring.tail=44;
    tick+=2000000;
    if(gaokun_live_return(false) || desktop.vm.attempts || p.pendingHandle!=7 ||
       p.scan.cpu || s.restores || p.held!=LivePanel::Posted || p.bus.regs!=regs)return false;
    if(mode!=LateRefresh::Stalled)ring.done=44;
    if(mode==LateRefresh::Busy) {
        denyGate=true;
        const bool early=gaokun_live_return(false);
        denyGate=false;
        if(early || desktop.vm.retired || p.pendingHandle!=7 || p.bus.regs!=regs ||
           !p.lateFence || p.held!=LivePanel::Posted)return false;
    }
    badMarker=mode==LateRefresh::Marker;
    const bool allowed=gaokun_live_return(false);
    badMarker=false;
    const bool expected=mode==LateRefresh::Done || mode==LateRefresh::Busy;
    const bool retired=mode!=LateRefresh::Stalled;
    if(allowed!=expected || locked || queued || desktop.vm.attempts!=unsigned(retired) ||
       desktop.vm.retired!=unsigned(retired) || p.lateRetired!=unsigned(retired) ||
       p.lateResumed!=unsigned(expected) || p.pendingHandle!=(retired?0u:7u) ||
       p.job.armed!=expected || p.lateFence!=(expected?0u:43u) ||
       p.stop!=(expected?0u:retired?8u:5u) || p.held!=(retired?LivePanel::Idle:LivePanel::Posted) ||
       p.scan.cpu!=unsigned(expected) || s.restores!=unsigned(expected) ||
       s.active()==expected || s.posts || p.fresh)return false;
    if(!allowed) {
        if(p.bus.regs!=regs || !std::all_of(dst.begin(),dst.end(),[](auto v){return v==guard;}))
            return false;
    } else {
        // Native pitch and dimensions. Change a pixel on the first row of
        // the second band. Verify every output pixel independently.
        const auto value=[](unsigned x,unsigned y) {
            return (x==width/2 && y==16) ? 0xffabcdefu : 0xff000000u|(y<<12)|x;
        };
        std::vector<uint32_t> src(pixels);
        for(unsigned y=0;y<height;++y)for(unsigned x=0;x<width;++x)src[y*width+x]=value(x,y);
        if(!gaokunLandscape<uint32_t>(dst.data()+2,bgraBytes,height*4,src.data(),bgraBytes,
                                      bgraPitch,width,height,1,[](uint32_t v){return v;}))return false;
        for(unsigned x=0;x<width;++x)for(unsigned j=0;j<height;++j)
            if(dst[2+x*height+j]!=value(x,height-1-j))return false;
        if(dst.front()!=guard || dst[1]!=guard || dst[pixels+2]!=guard || dst.back()!=guard)return false;
    }
    std::printf("late_refresh mode=%u cpu=%u retired=%u stop=%u pinned=%u\n",unsigned(mode),
                p.scan.cpu,desktop.vm.retired,p.stop,unsigned(!!p.pendingHandle));
    return true;
}

int main() {
    std::setbuf(stdout,nullptr);
    bool ok=true;
    for(auto link:{Link::Ready,Link::CaughtUp,Link::Fault,Link::Late})
        ok &= reblank(link);
    for(unsigned n:{1u,17u,80u})ok &= reblank(Link::Late,n);
    ok &= reblank(Link::Late,50,1000);
    ok &= reblank(Link::Late,0,1000,true);
    for(auto edge:{Veto::NoProgress,Veto::TwoAhead,Veto::OtherPost,Veto::Missing,
                   Veto::Invalid,Veto::Flush,Veto::Crop,Veto::Decode,Veto::Ordinary,Veto::Shutdown})
        ok &= veto(edge);
    for(auto tail:{Tail::Clean,Tail::Crop,Tail::Decode,Tail::MissingSecondary})
        for(bool reposted:{false,true})ok &= wrapAtDeadline(tail,reposted);
    for(bool shutdown:{false,true})for(bool catches:{false,true})secondReturn(shutdown,catches);
    for(auto mode:{Refresh::Ready,Refresh::NoWait,Refresh::Split,Refresh::Timeout})
        for(bool irq:{false,true})if(!mergedRefresh(mode,irq)) {
            std::printf("refresh_failure merged mode=%u irq=%u\n",unsigned(mode),unsigned(irq));
            ok=false;
        }
    for(auto mode:{LateRefresh::Done,LateRefresh::Busy,LateRefresh::Marker,LateRefresh::Stalled})
        if(!lateRefresh(mode)) {
            std::printf("refresh_failure late mode=%u\n",unsigned(mode));
            ok=false;
        }
    return ok?0:1;
}
