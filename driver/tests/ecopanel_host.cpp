// SPDX-License-Identifier: BSD-2-Clause-Patent
// clang++ -std=c++17 -O2 tests/ecopanel_host.cpp -o ecopanel_host
#include "../board/gaokun3/display/GaokunDpuRefresh.h"
#include "../board/gaokun3/display/GaokunPanelRate.h"
#include "../board/gaokun3/native/GaokunLidStandby.h"
#include "../board/gaokun3/native/GaokunTouchStats.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {
using namespace GaokunDpuRefresh;
constexpr unsigned ht=427, flush=kCtlBase+kCtlFlushRegOff;
constexpr unsigned period=kIntf1Base+kIntfVsyncPerF0Off;
constexpr unsigned line=kIntf1Base+kIntfLineCntOff;
constexpr unsigned peerLine=kIntf2Base+kIntfLineCntOff;

struct Bus {
    mutable std::vector<unsigned> regs;
    mutable unsigned reads=0, peerReads=0;
    unsigned writes=0, waits=0, blankWaits=0, latchAt=160;
    bool frozen=false, pendingRestore=false, critical=false, held=false;
    mutable bool crossBlank=false;
    explicit Bus(unsigned length=kDsiLen):regs(length/4) {}
    bool map(unsigned, unsigned bytes) {return bytes==regs.size()*4;}
    unsigned &at(unsigned off) const {return regs.at(off/4);}
    void lines(unsigned value) const {at(line)=at(peerLine)=value;}
    unsigned read(unsigned off) const {
        ++reads;
        if(off==peerLine)++peerReads;
        if(off==flush && held && crossBlank) {
            crossBlank=false;
            advance(1);
            lines(100); // The safe window expires during scan qualification.
        }
        return at(off);
    }
    void write(unsigned off,unsigned val) {++writes;at(off)=val;}
    void advance(unsigned frames) const {
        for(auto b : {kIntf1Base,kIntf2Base})at(b+kIntfFrameCntOff)+=frames;
        at(flush)=0;
    }
    void delayUs(unsigned us) {
        assert(!critical);
        switch(us) {
        case 100: assert(held); ++blankWaits; break;
        case 50:
            assert(held);
            if(++waits==latchAt) {advance(1);lines(100);}
            break;
        case 50000: assert(!held); if(!frozen)advance(6); break;
        case 20: assert(held); lines(kVfpSafeLine); break;
        case 25000:
            assert(!held);
            advance(2);
            if(pendingRestore)at(flush)=kCtlFlushIntfBit;
            break;
        default: assert(false);
        }
    }
};

struct Panel {
    Bus mdss{kMdss0Len}, dpu{kDpu0Len}, master, slave;
    SwitchReport report{};
    TimingReceipt receipt{};
    GaokunPanelRate::Report adoption{};
    unsigned packets=0, sleeps=0, touchChecks=0;
    bool touch=true, preempt=false;
    Panel() {
        mdss.at(kMdssHwVersion)=0x80000000U;
        dpu.at(kCtlBase+kCtlIntfActiveOff)=6;
        dpu.at(kIntf1Base+kIntfTimingEnOff)=1;
        for(auto b : {kIntf1Base,kIntf2Base}) {
            dpu.at(b+kIntfStatusOff)=1;
            dpu.at(b+kIntfHsyncCtlOff)=ht<<16;
            dpu.at(b+kIntfCfg2Off)=0x1001;
            dpu.at(b+kIntfCfgOff)=kIntfCfgProgFetchBit;
            dpu.at(b+kIntfProgFetchOff)=2583*ht+1;
            dpu.at(b+kIntfVsyncPerF0Off)=kVtotal60Hz*ht;
        }
        dpu.lines(kVfpSafeLine);
        for(auto host : {&master,&slave}) {
            host->at(kDsi6gHwVerOff)=1;
            host->at(kDsiCtrlOff)=0x1f3;
            host->at(kDsiActiveVOff)=(kVactiveEnd<<16)|22;
            host->at(kDsiTotalOff)=((kVtotal60Hz-1)<<16)|(ht-1);
        }
    }
    static bool gate(bool acquire,void *arg) {
        auto &d=static_cast<Panel *>(arg)->dpu;
        assert(!d.critical && d.held!=acquire);
        d.held=acquire;
        return true;
    }
    static bool adopt(void *arg) {
        auto &p=*static_cast<Panel *>(arg);
        assert(!p.dpu.held);
        return GaokunPanelRate::adopt(p.adoption,
            [&](const GaokunPanelRate::Packet &packet){++p.packets;return packet.bytes!=0;},
            [&](unsigned ms){assert(ms==50);++p.sleeps;});
    }
    const char *up(bool ordered=true) {
        Survey survey{};
        Retiming ops{this,adopt,[](void *arg,bool enter) {
            auto &p=*static_cast<Panel *>(arg);
            auto &d=p.dpu;
            assert(d.held && d.critical!=enter);
            if(enter && p.preempt)d.advance(1); // Same line next frame, before IRQ exclusion.
            d.critical=enter;
        }};
        auto post=[](void *arg) {
            auto &p=*static_cast<Panel *>(arg);
            assert(!p.dpu.held && !p.dpu.critical);
            ++p.touchChecks;
            return p.touch;
        };
        auto result=switchTo120Hz(mdss,dpu,master,slave,survey,report,post,this,
                                  &receipt,gate,this,ordered?&ops:nullptr);
        assert(!dpu.held && !dpu.critical);
        return result;
    }
    const char *down() {
        dpu.lines(kVfpSafeLine);
        auto result=restoreOnTouchLoss(mdss,dpu,master,slave,receipt,report,gate,this);
        assert(!dpu.held && !dpu.critical);
        return result;
    }
    unsigned writes() const {return dpu.writes+master.writes+slave.writes;}
};

void testRecovery() {
    Panel delayed;
    delayed.preempt=delayed.dpu.frozen=true;
    const auto stale=delayed.up();
    std::printf("preempted before DSI stores, then stalled: %s\n",stale);
    assert(!std::strcmp(stale,"stalled-rollback") && !delayed.touchChecks);
    assert(!delayed.receipt.armed && delayed.report.rollbackVerified);
    Panel p;
    p.dpu.frozen=true;
    const auto stopped=p.up();
    std::printf("one edge then stalled: %s, touch checks %u\n",stopped,p.touchChecks);
    assert(!std::strcmp(stopped,"stalled-rollback"));
    assert(!p.touchChecks && !p.receipt.armed && p.report.rollbackVerified);
    assert(p.report.fcDelta==1 && p.report.vtotalAfter==kVtotal60Hz);
    Panel lost;
    lost.touch=false;
    assert(!std::strcmp(lost.up(),"touch-rollback"));
    assert(lost.touchChecks==1 && lost.report.rollbackVerified && !lost.receipt.armed);
    Panel pending;
    assert(!std::strcmp(pending.up(),"latched"));
    pending.dpu.pendingRestore=true;
    assert(!std::strcmp(pending.down(),"unverified"));
    assert(!pending.report.rollbackVerified && !pending.receipt.armed);
}

void testBurstsAndClocks() {
    Panel p;
    unsigned totalReads=0, totalWaits=0;
    // Vary the remaining old porch from one poll through 8 ms. Keep the
    // same receipt owner and adoption report across repeated transitions.
    for(unsigned wait : {1U,8U,80U,160U}) {
        const auto start=p.dpu.reads;
        for(unsigned i=0;i<64;++i) {
            p.dpu.latchAt=wait;
            p.dpu.waits=0;
            p.preempt=i%2!=0;
            assert(!std::strcmp(p.up(),"latched") && p.dpu.waits==wait);
            totalWaits+=p.dpu.waits;
            assert(p.report.fcDelta==7U+unsigned(p.preempt) && p.receipt.armed);
            assert(!std::strcmp(p.down(),"restored") && !p.receipt.armed);
        }
        totalReads+=p.dpu.reads-start;
    }
    std::printf("256 cycles: waits=%u DPU reads=%u adoption sleeps=%u\n",
                totalWaits,totalReads,p.sleeps);
    assert(totalWaits==15936 && p.sleeps==1 && p.packets==3 && p.touchChecks==256);

    // A valid 32-bit frame wrap is distinct from a discontinuous timebase.
    Cadence cadence{};
    char row[96]{};
    uint64_t now=UINT64_MAX-1000000;
    auto sample=[&]{return cadence.sample(p.dpu,[&]{return now;},row,sizeof(row));};
    for(auto b : {kIntf1Base,kIntf2Base})p.dpu.at(b+kIntfFrameCntOff)=UINT32_MAX-10;
    assert(!sample());
    p.dpu.advance(30);
    now+=500000;
    assert(sample() && std::strstr(row,"us=500000 a=30 b=30 "));
    now+=500001;
    assert(sample() && std::strstr(row,"unavailable") && !cadence.havePrevious);
    assert(!GaokunPanelMode::perProcSubmitActive(UINT64_MAX-200,now));
    now=1000;
    assert(!sample());
    const auto quiet=p.dpu.reads;
    for(unsigned i=0;i<1000;++i)assert(!sample());
    assert(p.dpu.reads==quiet);
}

void testPolling() {
    Panel p;
    p.dpu.advance(UINT32_MAX-2);
    assert(!std::strcmp(p.up(),"latched"));
    assert(p.report.fcDelta==7 && p.receipt.armed && p.touchChecks==1);
    std::printf("160 waits in old VFP: %u DPU reads\n",p.dpu.reads);
    assert(p.dpu.waits==160 && p.dpu.reads<300);
    const auto writes=p.writes();
    ++p.dpu.at(period);
    assert(!std::strcmp(p.down(),"drift") && p.receipt.armed && p.writes()==writes);
    --p.dpu.at(period);
    assert(!std::strcmp(p.down(),"restored") && p.report.rollbackVerified);
    const auto reads=p.dpu.reads;
    assert(!std::strcmp(p.down(),"unarmed") && p.dpu.reads==reads);
    Panel noLatch;
    noLatch.dpu.latchAt=0;
    assert(!std::strcmp(noLatch.up(),"dsi-rollback"));
    assert(noLatch.dpu.waits==500 && noLatch.dpu.reads<650 && !noLatch.touchChecks);
    assert(noLatch.report.rollbackVerified && !noLatch.receipt.armed);
    for(bool crossing : {false,true}) {
        Panel timeout;
        if(crossing)timeout.dpu.crossBlank=true;
        else timeout.dpu.lines(100);
        const auto result=timeout.up();
        std::printf("crossing=%u: %s, peer line reads %u\n",unsigned(crossing),result,timeout.dpu.peerReads);
        assert(!std::strcmp(result,"safe-line-timeout") && !timeout.writes());
        assert(timeout.dpu.blankWaits==200 && timeout.dpu.peerReads<=2);
    }
}

void testQualification() {
    Panel legacy;
    assert(!std::strcmp(legacy.up(false),"latched"));
    assert(!legacy.dpu.waits && !legacy.receipt.ordered && !legacy.packets);
    assert(!std::strcmp(legacy.down(),"restored"));
    Panel mismatch;
    mismatch.slave.at(kDsiCtrlOff)=0;
    assert(!std::strcmp(mismatch.up(),"panel-geometry"));
    assert(!mismatch.packets && !mismatch.writes() && !mismatch.receipt.armed);
    Panel preset;
    for(auto b : {kIntf1Base,kIntf2Base})
        preset.dpu.at(b+kIntfVsyncPerF0Off)=kVtotal120Hz*ht;
    for(auto host : {&preset.master,&preset.slave})
        host->at(kDsiTotalOff)=((kVtotal120Hz-1)<<16)|(ht-1);
    assert(!std::strcmp(preset.up(),"preset"));
    assert(!std::strcmp(preset.down(),"unarmed") && !preset.packets && !preset.writes());
}

void testCoverAndRate() {
    using namespace gaokun_standby;
    static_assert(GaokunPanelMode::liveWithCover(1,true,9,5,true,false));
    static_assert(!GaokunPanelMode::liveReady(1,true,false));
    TouchLidGate lid{};
    Panel p;
    GaokunRuntimeRate rate{};
    assert(!rate.request(120));
    rate.enable();
    assert(lid.step(true)==TouchAction::Release);
    for(unsigned round=0;round<8;++round) {
        p.dpu.waits=0;
        assert(rate.request(120) && rate.claim()==120 && rate.hz()==60);
        assert(!rate.request(120) && !rate.claim());
        assert(!std::strcmp(p.up(),"latched") && p.receipt.armed);
        rate.complete(120,0);
        for(unsigned i=0;i<256;++i) {
            assert(lid.step(true)==TouchAction::Drop && !effectiveBacklightLevel(800,true));
            assert(rate.request(120) && !rate.pending() && !rate.claim());
        }
        assert(rate.claim(true)==60 && rate.hz()==120);
        assert(!std::strcmp(p.down(),"restored") && p.report.rollbackVerified);
        rate.complete(60,4);
    }
    assert(rate.changes()==16 && rate.hz()==60 && p.packets==3 && p.sleeps==1);
    assert(lid.step(false)==TouchAction::Pass && effectiveBacklightLevel(800,false)==800);
}
}

int main() {
    std::setvbuf(stdout,nullptr,_IONBF,0);
    testBurstsAndClocks();
    testRecovery();
    testPolling();
    testQualification();
    testCoverAndRate();
    std::puts("PASS ordered refresh, recovery, bounded reads and cover standby");
    return 0;
}
