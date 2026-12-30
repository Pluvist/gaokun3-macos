// SPDX-License-Identifier: BSD-2-Clause-Patent
// clang++ -std=c++17 -O2 tests/panel_tune_host.cpp -o panel_tune_host
#include "../board/gaokun3/display/GaokunDpuRefresh.h"
#include "../board/gaokun3/display/GaokunDpuUbwcRot.h"
#include "../board/gaokun3/native/GaokunTouchStats.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {
using namespace GaokunDpuProbe;
using namespace GaokunDpuRefresh;
using namespace gaokun::dpu_ubwc_rot;
constexpr unsigned flush = kCtlBase + kCtlFlushRegOff;
constexpr unsigned fault = kVigBase + kSsppStride + GaokunDsiProbe::kSsppUbwcErrOff;
constexpr unsigned ht = 427;

// A boundary can land between the first frame reads and the rereads
// bracketing CTL_FLUSH. No elapsed-time estimate grants a latch.
struct Bus {
    mutable std::vector<uint32_t> regs = std::vector<uint32_t>(kDpu0Len/4);
    mutable unsigned edges=0, flushReads=0, reads=0, loseSlaveOn=0;
    unsigned pauses=0, writes=0;
    bool injectError=false;
    bool map(unsigned, unsigned) { return true; }
    uint32_t &at(unsigned off) const { return regs.at(off/4); }
    void advance() const {
        for(auto b : {kIntf1Base,kIntf2Base}) ++at(b+kIntfFrameCntOff);
        at(flush) &= ~(3U | kCtlFlushIntfBit);
    }
    uint32_t read(unsigned off) const {
        ++reads;
        if(off==kIntf2Base+kIntfStatusOff && loseSlaveOn && !--loseSlaveOn) return 0;
        if(off==flush) {
            ++flushReads;
            if(edges) { --edges; advance(); }
        }
        return at(off);
    }
    void write(unsigned off,uint32_t value) {
        ++writes;
        if(off==flush) at(off)|=value;
        else if((off==fault || off==fault-kSsppStride) && value==kUbwcErrClearBit) at(off)=0;
        else at(off)=value;
    }
    void barrier() {}
    uint64_t us() const { return pauses*1000ULL; }
    void pause() {
        ++pauses;
        advance();
        if(injectError) at(fault)=1;
    }
    void delayUs(unsigned) {
        advance();
        for(auto b : {kIntf1Base,kIntf2Base}) at(b+kIntfLineCntOff)=100;
    }
};

struct Panel {
    Bus mdss,dpu;
    Scanout<Bus,Bus> scan{mdss,dpu};
    explicit Panel(bool rotate=true) {
        mdss.at(kMdssHwVersion)=kMdssHwVerDpu80;
        mdss.at(GaokunDsiProbe::kMdssUbwcDecVerOff)=kUbwcDecHwVer40;
        mdss.at(GaokunDsiProbe::kMdssUbwcStaticOff)=0x103e;
        mdss.at(GaokunDsiProbe::kMdssUbwcCtrl2Off)=2;
        mdss.at(GaokunDsiProbe::kMdssUbwcPredOff)=1;
        dpu.at(kCtlBase+kCtlFetchPipeOff)=0x30000;
        dpu.at(kCtlBase+kCtlIntfActiveOff)=6;
        dpu.at(kCtlBase+kCtlDscActiveOff)=3;
        dpu.at(flush)=1U<<29;
        dpu.at(kIntf1Base+kIntfTimingEnOff)=1; // Slave EN can be clear.
        for(auto b : {kIntf1Base,kIntf2Base}) {
            dpu.at(b+kIntfStatusOff)=1;
            dpu.at(b+kIntfHsyncCtlOff)=ht<<16;
            dpu.at(b+kIntfCfg2Off)=0x1001;
            dpu.at(b+kIntfCfgOff)=kIntfCfgProgFetchBit;
            dpu.at(b+kIntfProgFetchOff)=2583*ht+1;
            dpu.at(b+kIntfVsyncPerF0Off)=kVtotal60Hz*ht;
        }
        for(unsigned i=0;i<2;++i) {
            const auto b=kVigBase+i*kSsppStride;
            dpu.at(b+kQseedBaseOff+kQseedHwVerOff)=0x3000;
            dpu.at(b+kSsppSrcFmtOff)=0x237ff;
            dpu.at(b+kSsppSrc0AddrOff)=gaokun::packed::boot;
            dpu.at(b+kSsppYStride0Off)=6400;
            dpu.at(b+kSsppUnpackOff)=0x03020001;
            dpu.at(b+kSsppOpModeOff)=0x80000000;
            dpu.at(b+kSsppSrcXyOff)=i*800;
            dpu.at(b+kSsppSrcSizeOff)=dpu.at(b+kSsppOutSizeOff)=(2560U<<16)|800;
        }
        enter(rotate);
    }
    void enter(bool rotate) {
        const SurfaceDesc slots[]={fullUbwcSurface(1,rotate),fullUbwcSurface(0,rotate)};
        assert(scan.preflight<false>(16,false) && scan.enter(slots,2));
    }
    void post() {
        const unsigned slot=scan.activeSlot()^1U;
        assert(scan.acquireFlagIova(slot));
        assert(scan.present(slot,true,true) && scan.held());
        dpu.flushReads=dpu.pauses=0;
    }
    void edgeFlip() {
        post();
        const unsigned flips=scan.flips, writes=dpu.writes;
        dpu.edges=1;
        assert(scan.drain());
        assert(dpu.pauses==0 && dpu.flushReads==2);
        assert(!scan.held() && scan.flips==flips+1 && dpu.writes==writes);
    }
};

void testRateChange() {
    Panel panel;
    auto &dpu=panel.dpu;
    GaokunRuntimeRate rate{};
    rate.enable();
    assert(rate.hz()==60);
    panel.edgeFlip();
    Bus master,slave;
    for(auto *host : {&master,&slave}) {
        host->at(kDsi6gHwVerOff)=1;
        host->at(kDsiCtrlOff)=0x1f3;
        host->at(kDsiActiveVOff)=(kVactiveEnd<<16)|22;
        host->at(kDsiTotalOff)=((kVtotal60Hz-1)<<16)|(ht-1);
    }
    auto gate=[](bool acquire,void *ctx) {
        return !acquire || static_cast<Panel *>(ctx)->scan.readyForTiming();
    };
    auto ok=[](void *) { return true; };
    Retiming ops{nullptr,ok,[](void *,bool) {}};
    Survey survey{};
    SwitchReport report{};
    TimingReceipt receipt{};
    auto blank=[&] {
        for(auto b : {kIntf1Base,kIntf2Base}) dpu.at(b+kIntfLineCntOff)=kVfpSafeLine;
    };
    blank();
    assert(rate.request(120) && rate.claim()==120 && rate.hz()==60);
    assert(!std::strcmp(switchTo120Hz(panel.mdss,dpu,master,slave,survey,report,ok,nullptr,
                                      &receipt,gate,&panel,&ops),"latched"));
    assert(receipt.armed && report.activeLine==100 && report.vtotalAfter==kVtotal120Hz);
    rate.complete(120,0);
    panel.edgeFlip();
    blank();
    assert(rate.request(60) && rate.claim()==60 && rate.hz()==120);
    assert(!std::strcmp(restoreOnTouchLoss(panel.mdss,dpu,master,slave,receipt,report,gate,&panel),
                        "restored"));
    assert(!receipt.armed && report.rollbackVerified && report.vtotalAfter==kVtotal60Hz);
    rate.complete(60,0);
    panel.edgeFlip();
    assert(rate.hz()==60 && rate.changes()==2);
}

void testPoll() {
    Panel panel(false);
    auto &bus=panel.dpu;
    auto &scan=panel.scan;
    panel.post();
    assert(!scan.poll() && bus.flushReads==1);
    bus.at(kIntf1Base+kIntfStatusOff)=0;
    assert(!scan.poll() && bus.flushReads==1); // Inactive engine.
    bus.at(kIntf1Base+kIntfStatusOff)=1;
    bus.at(kIntf2Base+kIntfStatusOff)=UINT32_MAX;
    assert(!scan.poll() && bus.flushReads==1);
    bus.at(kIntf2Base+kIntfStatusOff)=1;
    bus.edges=2;
    assert(!scan.poll() && bus.flushReads==3 && scan.held()); // Bounded retry.
    bus.at(flush)|=3;
    assert(!scan.poll() && scan.held());
    bus.at(flush)&=~3U;
    ++bus.at(kIntf2Base+kIntfFrameCntOff);
    assert(!scan.poll() && scan.held());
    ++bus.at(kIntf1Base+kIntfFrameCntOff);
    bus.loseSlaveOn=2; // Candidate still needs the closing status reads.
    assert(!scan.poll() && scan.held() && bus.loseSlaveOn==0);
    auto &addr=bus.at(kVigBase+kSsppStride+kSsppSrc0AddrOff);
    addr^=4096;
    bus.edges=1;
    assert(!scan.poll() && scan.held()); // Even a fresh bracket needs both slot readbacks.
    addr^=4096;
    bus.edges=1;
    assert(scan.poll() && !scan.held() && bus.pauses==0);
    assert(scan.activeSlot()==1 && scan.flips==2 && scan.posts==1);
}

void testSteadyWork() {
    // Full rotated UBWC acquire + post + polls. a8e3124 used 211 reads
    // and 5 writes per frame plus 13 reads per unchanged counter pair.
    constexpr unsigned frames=60;
    for(unsigned missed : {0,3}) for(unsigned pending : {0,1,4}) {
        Panel panel;
        auto &bus=panel.dpu;
        auto &scan=panel.scan;
        scan.intervals.enabled=true;
        bus.reads=bus.writes=0;
        for(unsigned i=0;i<frames;++i) {
            panel.post();
            for(unsigned j=0;j<pending;++j) assert(!scan.poll() && scan.held());
            for(unsigned n=0;n<=missed;++n) bus.advance();
            assert(scan.poll() && !scan.held() && !bus.pauses);
            const auto reads=bus.reads;
            assert(scan.poll() && bus.reads==reads);
        }
        assert(bus.reads<=frames*(211+9*pending) && bus.writes==frames*5);
        assert(scan.posts==frames && scan.flips==frames+1);
        using Intervals=gaokun::packed::LatchIntervals;
        unsigned counts[Intervals::Count]{};
        assert(scan.intervals.snapshot(counts));
        assert(counts[Intervals::Late]==(missed?frames:0));
        assert(counts[missed?Intervals::Four:Intervals::One]==frames-1);
    }
}

void testCounterRange() {
    Panel panel;
    auto &bus=panel.dpu;
    auto &scan=panel.scan;
    auto frame=[&](uint32_t value) {
        for(auto b : {kIntf1Base,kIntf2Base}) bus.at(b+kIntfFrameCntOff)=value;
    };
    frame(UINT32_MAX-1);
    assert(!scan.pollPending());
    panel.post();
    assert(scan.pollPending());
    bus.at(flush)&=~3U;
    for(uint32_t count : {UINT32_MAX-1,UINT32_MAX-2,0x7ffffffeU,UINT32_MAX}) {
        frame(count);
        assert(!scan.poll() && scan.held() && scan.pollPending());
    }
    frame(0);
    assert(scan.poll() && !scan.held() && !scan.pollPending() && !bus.pauses && scan.flips==2);
}

void testPacked() {
    Panel panel;
    assert(panel.scan.restore());
    auto &bus=panel.dpu;
    gaokun::packed::Scanout<Bus> scan(bus);
    std::vector<uint32_t> src(gaokun::packed::bytes/4),dst(src.size());
    assert(scan.seed(dst.data(),src.data()));
    assert(scan.acquire(1) && scan.present(1,true,true));
    bus.edges=1;
    Scan sample{};
    assert(!readScan(bus,sample) && !sample.activeMask); // Probes stay single-shot.
    bus.edges=1;
    assert(scan.drain() && !scan.held() && scan.drains==0 && scan.stallUs==0);
    assert(scan.flips==1 && scan.posts==1 && scan.restore());
}

void testDecodeError() {
    Panel panel;
    panel.post();
    panel.dpu.injectError=true;
    auto &scan=panel.scan;
    assert(!scan.drain() && scan.lastError()==Error::UbwcDecodeErr && scan.held());
    assert(!scan.pollPending()); // held for recovery, no progress possible from polling
    assert(panel.dpu.pauses==1 && scan.ubwcErrors==1 && scan.activeSlot()==0);
    assert(!scan.readyForTiming() && !scan.acquireFlagIova(0));
    panel.dpu.injectError=false;
    panel.dpu.at(fault)=0;
    assert(!scan.poll() && scan.held() && scan.flips==1);
    const auto writes=panel.dpu.writes;
    panel.dpu.at(kIntf1Base+kIntfStatusOff)=0;
    assert(!scan.restore(true) && scan.held() && scan.active() && panel.dpu.writes==writes);
    panel.dpu.at(kIntf1Base+kIntfStatusOff)=1;
    assert(scan.restore() && !scan.held() && !scan.active());
}

void testReopen() {
    Panel panel;
    auto &bus=panel.dpu;
    auto &scan=panel.scan;
    using Intervals=gaokun::packed::LatchIntervals;
    scan.intervals.enabled=true;
    panel.post();
    bus.advance();
    assert(scan.poll());
    panel.post();
    bus.edges=1;
    assert(scan.restore(true) && !scan.active() && !scan.held()); // CPU blank.
    for(auto b : {kIntf1Base,kIntf2Base}) bus.at(b+kIntfStatusOff)=0;
    const unsigned reads=bus.reads, writes=bus.writes, pauses=bus.pauses;
    assert(scan.poll() && !scan.readyForTiming() && scan.restore(true));
    assert(bus.reads==reads && bus.writes==writes && bus.pauses==pauses);
    for(auto b : {kIntf1Base,kIntf2Base}) {
        bus.at(b+kIntfStatusOff)=1;
        bus.at(b+kIntfFrameCntOff)+=100;
    }
    panel.enter(true);
    panel.post();
    bus.advance();
    assert(scan.poll());
    unsigned counts[Intervals::Count]{};
    assert(scan.intervals.snapshot(counts));
    assert(counts[Intervals::Seen]==3 && counts[Intervals::One]==1);
    assert(counts[Intervals::Gaps]==2 && !counts[Intervals::Longer]);
}
}

int main() {
    testRateChange();
    testPoll();
    testSteadyWork();
    testCounterRange();
    testPacked();
    testDecodeError();
    testReopen();
    std::puts("PASS panel tune (60/120/60, queued flips, MMIO counts, decode failure, reopen)");
}
