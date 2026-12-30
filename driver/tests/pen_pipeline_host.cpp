// SPDX-License-Identifier: BSD-2-Clause-Patent
// Deterministic 339-byte TX1, independent master evidence, and padded IF0 packets.
// Synthetic acceptance test only. No captured users or hardware I/O.
#include "GaokunPenPipeline.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <initializer_list>

namespace {
using namespace gkpen;
using namespace gkpen::spi20;
constexpr uint8_t descriptor[]={6,10,255,9,3,0xa1,1,0x85,0x55,0x75,8,0x95,10,9,4,0x81,2,0xc0};
constexpr PenSetup setup{PenPitch::Csot,Hpp3Mode::Raw12,20000,15000,true};
unsigned value(const uint8_t *p) { return unsigned(p[0]) | (unsigned(p[1])<<8); }
struct Sink {
    unsigned block=0, attempts=0, sent=0, strokes=0, ups=0, flags=0, x=0, y=0, pressure=0;
    bool operator()(const uint8_t *p,unsigned n) {
        assert(n==8 && p[0]==1 && (p[1]==0 || p[1]==2 || p[1]==3));
        assert((p[1]==3)==(value(p+6)>0) && value(p+6)<=4095);
        ++attempts;
        if(block) { --block; return false; }
        if(!p[1]) assert(flags && x==value(p+2) && y==value(p+4));
        if(p[1]==3 && flags!=3) ++strokes;
        if(p[1]!=3 && flags==3) ++ups;
        ++sent;
        flags=p[1];x=value(p+2);y=value(p+4);pressure=value(p+6);
        return true;
    }
};
struct Rig {
    Sink sink{};
    PenPipeline<Sink> pipe{sink};
    Peer lease{1,0x83121a00U,12000000,20,0,0,true,true};
    uint8_t wire[wireBytes]{}, rx[wireBytes]{};
    Edge edge{};
    uint64_t now=0;
    unsigned index=0;
    Peer peer() const {return lease;}
    Edge takeEdge(){auto a=edge;edge={};return a;}
    uint64_t nowUs() const {return now;}
    Completion transfer(uint64_t id,const uint8_t *tx,uint8_t *p,size_t n,uint64_t end) {
        assert(id==lease.generation && tx==readEvent && n==wireBytes && end>=now+226);
        std::memcpy(p,wire,n);now+=226;
        return {Completion::Done,n};
    }
    bool start(PenSetup config=setup) {
        index=0;now=0;
        return pipe.begin(lease,now,config,descriptor,sizeof descriptor);
    }
    bool force(unsigned val,uint64_t sample,uint64_t dispatch=0) {
        const uint8_t b[16]={0x55,7,13,255,255,9,0,17,0,uint8_t(val),uint8_t(val>>8),3,2,1};
        return pipe.pressure({lease.generation,sample,dispatch?dispatch:sample},lease,b,sizeof b);
    }
    bool packet(uint64_t sample,unsigned a,unsigned b,unsigned c,unsigned d,uint64_t dispatch=0) {
        uint8_t report[16]={0x55,8,12};
        unsigned offset=3;
        for(unsigned raw:{a,b,c,d}) {
            report[offset++]=uint8_t(raw);
            report[offset++]=uint8_t(raw>>8);
        }
        return pipe.pressure({lease.generation,sample,dispatch?dispatch:sample},
                             lease,report,sizeof report);
    }
    void build(unsigned row=15,unsigned col=26,unsigned signal=4000) {
        std::memset(wire,0,sizeof wire);
        wire[3]=0x5a;wire[4]=0xa5;
        wire[7]=uint8_t(row);wire[9]=uint8_t(col);
        wire[173]=wire[175]=0xff;
        wire[91]=uint8_t(signal);wire[92]=uint8_t(signal>>8);
        unsigned sum=0;
        for(unsigned i=7;i<wireBytes;i+=2)sum+=value(wire+i);
        wire[5]=uint8_t(0u-sum);wire[6]=uint8_t((0u-sum)>>8);
    }
    bool frame(uint64_t t,bool contact=true,bool inRange=true,bool trusted=true,
               unsigned noise=0,bool touch=false,bool contactVerified=true) {
        edge={lease.generation,t,t+1000}; now=t+1;
        const auto read=readFrame(*this,rx);
        assert(read.status==Read::Complete);
        return pipe.frame(lease.generation,lease,read,
            {lease.generation,t,{t,++index,uint16_t(noise),touch},trusted,inRange,contactVerified,contact},now);
    }
    void entry() {
        build();
        const auto before=sink.sent;
        assert(frame(1000) && frame(2000) && sink.sent==before);
    }
    void down() {
        assert(start());entry();
        const auto strokes=sink.strokes;
        assert(force(4095,2700) && !sink.flags && frame(3000));
        assert(sink.flags==3 && sink.pressure==4095 && sink.strokes==strokes+1 && pipe.writer());
    }
};
void setupAndLoss() {
    Rig r;
    auto cfg=setup;
    cfg.panel=PenPitch::Unknown;
    assert(!r.start(cfg));++r.lease.generation;
    cfg=setup;cfg.verifiedLandscape=false;
    assert(!r.start(cfg));++r.lease.generation;
    cfg=setup;cfg.mode=Hpp3Mode::Unknown;
    assert(!r.start(cfg));++r.lease.generation;
    r.lease.cascadeReady=false;assert(!r.start());
    r.lease.cascadeReady=true;++r.lease.generation;
    assert(!r.pipe.begin(r.lease,0,setup,descriptor,sizeof descriptor-1));
    ++r.lease.generation;
    r.down();
    const auto gen=r.lease.generation;
    const auto x=r.sink.x,y=r.sink.y;
    assert(!r.pipe.disconnect(gen-1) && r.pipe.active());
    assert(!r.pipe.service(gen-1,r.lease,0) && r.sink.flags==3);
    assert(!r.pipe.begin(r.lease,0,setup,descriptor,sizeof descriptor));
    assert(r.force(0,3300) && r.sink.flags==2 && r.sink.x==x && r.sink.y==y && !r.pipe.writer());
    assert(r.force(4095,3300) && r.frame(4000) && r.sink.flags==2); // no resurrection on tie
    assert(r.force(4095,4300) && r.frame(5000) && r.sink.flags==3);
    assert(r.pipe.service(gen,r.lease,19300) && r.sink.flags==3);
    assert(r.pipe.service(gen,r.lease,19301) && r.sink.flags==2 && !r.pipe.writer());
    assert(r.pipe.service(gen,r.lease,25001) && !r.sink.flags && r.sink.ups==2);
    ++r.lease.generation;
    assert(!r.pipe.service(gen,r.lease,26000) && !r.pipe.active());
    r.down();
    assert(!r.pipe.service(r.lease.generation,r.lease,3226) && !r.pipe.active() && !r.sink.flags);
}
void ordered() {
    Rig r;assert(r.start());r.entry();
    assert(r.force(1200,2700) && r.force(3000,3100));
    assert(r.frame(3000) && r.sink.pressure==Hpp3Tip::curve(1200));
    assert(r.pipe.writer()->tipUs==2700);
    const unsigned sent=r.sink.sent;
    assert(!r.frame(3000) && r.sink.sent==sent);
    assert(r.frame(4000,false) && r.sink.flags==2 && !r.pipe.writer());
    assert(r.frame(5000,true,true,true,0,false,false) && r.sink.flags==2);
    assert(r.frame(6000) && r.sink.flags==2 && !r.pipe.writer()); // pressure predates tip-up
    assert(r.force(3000,6300) && r.frame(6500) && r.sink.pressure==Hpp3Tip::curve(3000));
    assert(r.frame(7000,true,true,true,3000) && !r.sink.flags);
    assert(r.frame(8000,true,true,true,0,true) && !r.sink.flags);
    assert(r.frame(9000,true,false) && !r.sink.flags);
    assert(r.frame(10000,true,true,false) && !r.sink.flags);
    assert(!r.force(4000,7000,6999) && !r.sink.flags); // clock regression disarms
}
// The HPP3 hover gate sees the scaled newest slot. No SPI frame or
// timer tick should be needed to clear an active stroke at a scaled zero.
void scaledHover() {
    for(auto mode:{Hpp3Mode::Raw12,Hpp3Mode::Raw14}) {
        const unsigned unit=mode==Hpp3Mode::Raw14?4:1;
        for(unsigned raw=0;raw<=4;++raw) for(bool tied:{false,true}) {
            Rig r;
            auto cfg=setup;cfg.mode=mode;
            assert(r.start(cfg));r.entry();
            assert(r.force(1200*unit,2700) && r.frame(3000) && r.pipe.writer());
            const unsigned x=r.sink.x,y=r.sink.y;
            const uint64_t sample=tied?2700:3300;
            assert(r.force(raw,sample,3400));
            const bool up=raw<unit;
            assert(r.sink.ups==unsigned(up) && bool(r.pipe.writer())==!up);
            assert(r.sink.flags==(up?2u:3u) && r.sink.x==x && r.sink.y==y);
            if(up) {
                assert(!r.sink.pressure && r.force(1200*unit,sample,3500));
                assert(r.frame(4000) && r.sink.flags==2 && !r.pipe.writer());
                assert(r.force(800*unit,4300) && r.frame(5000));
                assert(r.sink.pressure==Hpp3Tip::curve(800) && r.sink.strokes==2);
            }
        }
    }
    std::puts("PASS scaled IF0 zero, immediate hover, tied callback and clean recontact");
}
void slotOrder() {
    Rig bad;
    auto cfg=setup;cfg.order=static_cast<Hpp3Order>(255);
    assert(!bad.start(cfg) && !bad.pipe.active());
    for(auto mode:{Hpp3Mode::Raw12,Hpp3Mode::Raw14}) {
        const unsigned u=mode==Hpp3Mode::Raw14?4:1;
        for(auto order:{Hpp3Order::Direct,Hpp3Order::InCell}) {
            Rig r;
            cfg=setup;cfg.mode=mode;cfg.order=order;
            assert(r.start(cfg));r.entry();
            assert(r.packet(2350,0,0,0,400*u) && !r.sink.sent);
            assert(r.frame(2400) && r.sink.pressure==Hpp3Tip::curve(400));
            assert(r.packet(2700,400*u,800*u,1200*u,1600*u) && r.sink.sent==1);
            unsigned expected=Hpp3Tip::curve(400);
            auto point=[&](unsigned t,unsigned selected,unsigned newest,unsigned sample) {
                const unsigned mapped=Hpp3Tip::curve(order==Hpp3Order::Direct?newest:selected);
                expected=expected?(expected+mapped)/2:mapped;
                assert(r.frame(t) && r.sink.pressure==expected && r.sink.flags==3);
                assert(r.pipe.writer() && r.pipe.writer()->tipUs==sample &&
                       r.pipe.writer()->positionUs==t);
            };
            point(3000,400,1600,2700);
            assert(!r.frame(3000)); // duplicate XY cannot advance the cursor
            assert(r.packet(2700,1,2,3,4,3300)); // duplicate IF0 cannot replace it
            // New IF0 completes before dispatch of the preceding XY.
            assert(r.packet(4100,600*u,1000*u,1400*u,1800*u));
            point(4000,800,1600,2700);
            point(5000,600,1800,4100);
            point(6000,1000,1800,4100);
            point(7000,1400,1800,4100);
            point(8000,1800,1800,4100);
            point(9000,1800,1800,4100);
            // A scaled-zero first slot disables playback for the packet.
            assert(r.packet(9500,u-1,900*u,1300*u,2000*u));
            point(10000,2000,2000,9500);
            point(11000,2000,2000,9500);
            // A zero middle slot falls back for just that position.
            assert(r.packet(11500,400*u,u-1,900*u,1200*u));
            point(12000,400,1200,11500);
            point(13000,1200,1200,11500);
            point(14000,900,1200,11500);
            // Invalid history cannot hide a valid newest or its release.
            assert(r.packet(14500,900*u,0xffff,400*u,800*u));
            point(15000,800,800,14500);
            assert(r.packet(15500,400*u,800*u,1200*u,u-1));
            assert(!r.pipe.writer() && r.sink.flags==2 && r.sink.ups==1);
            assert(r.frame(16000) && r.sink.flags==2 && !r.sink.pressure);
            // On a new stroke the entire first packet uses the newest
            // amplitude. Its older slots have no separate capture times.
            ++r.lease.generation;
            assert(r.start(cfg));r.entry();expected=0;
            assert(r.packet(2700,400*u,800*u,1200*u,1600*u));
            point(3000,1600,1600,2700);
            assert(r.pipe.service(2,r.lease,17700) && r.pipe.writer());
            assert(r.pipe.service(2,r.lease,17701) && !r.pipe.writer() && r.sink.flags==2);
        }
    }
    std::puts("PASS Direct and InCell, overtaking, slot fallback, expiry and new generation");
}
void interruptedStroke() {
    for(auto order:{Hpp3Order::Direct,Hpp3Order::InCell}) {
        auto cfg=setup;cfg.order=order;
        Rig r;assert(r.start(cfg));r.entry();
        assert(r.packet(2700,4095,4095,4095,4095) && r.frame(3000));
        const auto x=int(r.sink.x),y=int(r.sink.y);
        PenPalm palm;
        PalmContact hands[]={{1,x,y,80,true},{2,x,y,4096,true},{3,x,y,4096,true},
                             {4,x,y,4096,true}};
        const PalmCalibration cal{1024,1024,4000,setup.positionAgeUs,setup.pressureAgeUs,true,1};
        assert(palm.frame(hands,2,false,3300,r.pipe.writer(),cal)==2);
        // A future match must survive expiry of the published pair.
        assert(r.packet(16900,4095,3600,3100,400));
        assert(r.pipe.service(1,r.lease,17700) && r.pipe.writer()->tipUs==2700);
        assert(r.pipe.service(1,r.lease,17701) && !r.pipe.writer());
        assert(r.sink.flags==3 && !r.sink.ups && r.sink.sent==1);
        assert(int(r.sink.x)==x && int(r.sink.y)==y);
        assert(palm.frame(hands,3,false,17701,r.pipe.writer(),cal)==2);
        assert(r.frame(18000) && r.pipe.writer()->tipUs==16900);
        assert(r.sink.strokes==1 && !r.sink.ups);
        // Preserve old admission decisions, hide only the new nearby palm.
        assert(palm.frame(hands,4,false,18227,r.pipe.writer(),cal)==10);
        assert(r.frame(19000,false) && !r.pipe.writer());
        assert(r.packet(19500,4095,3600,3100,400));
        for(unsigned t:{20000u,21000u,22000u})
            assert(r.frame(t) && r.sink.strokes==2 && r.sink.pressure==Hpp3Tip::curve(400));
        // Unverified contact revokes the writer. Return on the newest
        // slot only, even with partial playback in the same packet.
        assert(r.packet(22500,4095,3600,3100,400) && r.frame(23000));
        assert(r.frame(24000,true,true,true,0,false,false) && !r.pipe.writer());
        assert(r.frame(25000) && r.sink.pressure==Hpp3Tip::curve(400));
        assert(!r.packet(10000,0,0,0,0,25228) && r.pipe.writer());
        assert(r.packet(25800,4095,4095,4095,0) && !r.pipe.writer());
        assert(r.packet(26000,4095,3600,3100,400) && r.frame(27000));
        assert(r.sink.pressure==Hpp3Tip::curve(400) && r.sink.strokes==4);
    }
    Rig blocked;blocked.down();
    blocked.sink.block=1;
    assert(!blocked.pipe.service(1,blocked.lease,17701) && !blocked.pipe.writer());
    assert(!blocked.pipe.active() && blocked.pipe.releasePending());
    assert(!blocked.pipe.service(1,blocked.lease,17702) && !blocked.pipe.releasePending());
    assert(!blocked.sink.flags && blocked.sink.ups==1);
    std::puts("PASS matched expiry with pending IF0, rejected lift, palm tracks and recontact");
}
// Synthetic alternating slave cadence from EGoTouchRev, IF0 every
// 14 ms within the 15 ms budget. An older matched pressure can expire
// while the newer packet waits for its first XY. Never split the stroke.
void continuousStroke() {
    for(auto order:{Hpp3Order::Direct,Hpp3Order::InCell}) {
        Rig r;auto cfg=setup;cfg.order=order;
        assert(r.start(cfg));r.entry();
        uint64_t next=2700,t=3000;
        for(unsigned i=0;i<250;++i) {
            if(next<=t+227) {
                assert(r.packet(next,400,400,400,400));
                next+=14000;
            }
            assert(r.frame(t) && r.sink.pressure==Hpp3Tip::curve(400));
            assert(r.pipe.writer() && r.sink.strokes==1 && !r.sink.ups);
            t+=i%2?5290:3040;
        }
    }
    std::puts("PASS contiguous 250-frame stroke in both pressure orders");
}
void clockWrap() {
    for(auto order:{Hpp3Order::Direct,Hpp3Order::InCell}) {
        Rig r;r.build();
        auto cfg=setup;cfg.order=order;
        constexpr auto base=UINT64_MAX-10000;
        assert(r.pipe.begin(r.lease,base,cfg,descriptor,sizeof descriptor));
        assert(r.frame(base+1000) && r.frame(base+2000));
        assert(r.packet(base+2700,400,800,1200,1600) && r.frame(base+3000));
        assert(r.pipe.service(1,r.lease,UINT64_MAX) && r.pipe.writer());
        assert(!r.pipe.service(1,r.lease,0) && !r.pipe.writer());
        assert(!r.pipe.active() && !r.sink.flags && r.sink.ups==1);
        assert(!r.start(cfg));
        ++r.lease.generation;
        assert(r.start(cfg));r.entry();
        assert(!r.packet(UINT64_MAX,400,800,1200,1600,2500));
        assert(r.frame(3000) && !r.pipe.writer() && r.sink.flags==2);
    }
    std::puts("PASS dispatch wrap, generation fence and stale pre-wrap sample");
}
void pressureAcrossLift() {
    for(unsigned sample : {3999u,4000u,4001u}) {
        Rig r;r.down();
        assert(r.frame(4000,false) && !r.pipe.writer());
        // A delayed pressure packet may reach IF0 after the tip-up.
        // Only a capture strictly newer than the lift can start a stroke.
        assert(r.force(2200,sample,4500) && r.frame(5000));
        if(sample<=4000) {
            assert(r.sink.flags==2 && !r.sink.pressure && !r.pipe.writer());
            assert(r.force(2200,5400) && r.frame(6000));
        }
        assert(r.sink.flags==3 && r.sink.pressure==Hpp3Tip::curve(2200));
        assert(r.pipe.writer() && r.pipe.writer()->tipUs==(sample<=4000?5400:sample));
    }
}
void lateZeroAndPalm() {
    // Only the offline rig supplies capture times and independent tip proof.
    const PalmCalibration cal{1024,1024,4000,setup.positionAgeUs,setup.pressureAgeUs,true,1};
    Rig only;
    assert(only.start());
    PenPalm visible;
    const PalmContact broad{1,1000,1000,4096,true};
    for(unsigned t=1000;t<=5000;t+=1000) {
        assert(only.force(t==3000 ? 0 : 4095,t));
        assert(!only.sink.attempts && !only.pipe.writer());
        assert(!visible.frame(&broad,1,false,t,only.pipe.writer(),cal));
    }
    assert(only.pipe.service(1,only.lease,30000) && !only.sink.attempts && !only.pipe.writer());

    for(unsigned capture:{3300u,3599u,3600u,3601u}) {
        Rig r;r.down();
        assert(r.force(0,3300) && r.sink.ups==1 && !r.pipe.writer());
        const int x=int(r.sink.x),y=int(r.sink.y);
        PalmContact hands[]={{1,x,y,4096,true},{2,x,y,4096,true},{3,x,y,4096,true}};
        PenPalm palm;
        assert(!palm.frame(hands,1,false,3300,r.pipe.writer(),cal));
        assert(r.force(2200,3600) && r.frame(4000) && r.sink.strokes==2);
        assert(r.pipe.writer() && r.pipe.writer()->tipUs==3600);
        assert(palm.frame(hands,2,false,4400,r.pipe.writer(),cal)==2);
        const unsigned sent=r.sink.sent;
        assert(r.force(0,capture,4500));
        // An older zero cannot cancel the next stroke. A tie revokes it.
        const bool older=capture<3600;
        assert(r.sink.sent==sent+unsigned(!older) && r.sink.ups==(older?1u:2u));
        assert(bool(r.pipe.writer())==older && r.sink.flags==(older?3u:2u));
        assert(r.sink.pressure==(older?Hpp3Tip::curve(2200):0u));
        const unsigned mask=older?6u:2u;
        assert(palm.frame(hands,3,false,4500,r.pipe.writer(),cal)==mask);
        assert(r.force(0,4700) && !r.pipe.writer() && r.sink.ups==2);
        assert(palm.frame(hands,3,false,4700,r.pipe.writer(),cal)==mask);
        hands[2].tracking=4;
        assert(palm.frame(hands,3,false,4701,r.pipe.writer(),cal)==2);
    }
    std::puts("PASS pressure alone, old/tied/new zero after recontact and concurrent palm tracks");
}
void sameCaptureWithdrawal() {
    for(unsigned variant=0;variant<2;++variant) {
        Rig r;r.down();
        const auto gen=r.lease.generation;
        const auto before=r.sink.sent;
        auto frame=[&](uint64_t edge,uint64_t now,bool trusted,bool present) {
            return r.pipe.frame(gen,r.lease,{Read::Complete,r.wire,edge,gen},
                {gen,edge,{edge,++r.index,0,false},trusted,present,true,true},now);
        };
        assert(!frame(3000,3400,true,true) && r.sink.sent==before);
        assert(frame(3000,4000,variant!=0,variant==0) && !r.pipe.writer());
        assert(!r.sink.flags && r.sink.ups==1);
        // Frames captured before the withdrawal was delivered must not
        // count towards re-entry or suppress an unrelated finger.
        for(unsigned edge=3100;edge<=4000;edge+=100)
            assert(!frame(edge,4100,true,true) && r.sink.sent==before+1);
        assert(r.force(1900,4300));
        assert(r.frame(4500) && r.frame(5500) && !r.sink.flags);
        // Pressure before re-entry must not be reused. Wait for fresh IF0.
        assert(r.frame(6500) && r.sink.flags==2 && !r.pipe.writer());
        assert(r.force(1900,6700,6800) && r.frame(7500));
        assert(r.sink.flags==3 && r.sink.strokes==2 && r.pipe.writer()->tipUs==6700);
    }
}
void sameCaptureTipLift() {
    Rig r;r.down();
    PenPalm policy;
    const PalmCalibration cal{1024,1024,4000,setup.positionAgeUs,setup.pressureAgeUs,true,1};
    const unsigned x=r.sink.x,y=r.sink.y;
    PalmContact hands[]={{7,int(x),int(y),80,true},{8,int(x),int(y),4096,true},
                         {9,int(x),int(y),4096,true}};
    assert(policy.frame(hands,2,false,3227,r.pipe.writer(),cal)==2);
    constexpr uint64_t limit=2700+setup.pressureAgeUs; // last inclusive tick of matched IF0
    auto correction=[](Rig &rig,uint64_t gen,bool known,bool down) {
        return rig.pipe.frame(1,rig.lease,{Read::Complete,rig.wire,3000,1},
            {gen,3000,{3000,3,0,false},true,true,known,down},limit);
    };
    assert(r.force(1200,limit-1000)); // next IF0 overtakes the tip correction
    assert(!correction(r,2,true,false) && !correction(r,1,false,false));
    assert(r.sink.sent==1 && r.pipe.writer());
    assert(correction(r,1,true,false));
    assert(r.sink.flags==2 && !r.sink.pressure && r.sink.x==x && r.sink.y==y);
    assert(!r.pipe.writer() && r.sink.ups==1);
    assert(!correction(r,1,true,false) && !correction(r,1,true,true) && r.sink.sent==2);
    // Keep the resting palm hidden, admit a new track and preserve the drag.
    assert(policy.frame(hands,3,false,limit,r.pipe.writer(),cal)==2);
    assert(r.frame(limit+1000) && r.sink.strokes==2 && r.sink.pressure==Hpp3Tip::curve(1200));
    assert(r.pipe.writer() && r.pipe.writer()->tipUs==limit-1000);
    assert(policy.frame(hands,3,false,limit+1227,r.pipe.writer(),cal)==2);

    Rig blocked;blocked.down();blocked.sink.block=1;
    assert(!correction(blocked,1,true,false));
    assert(!blocked.pipe.active() && !blocked.pipe.writer() && blocked.pipe.releasePending());
    assert(!blocked.pipe.service(1,blocked.lease,limit+1));
    assert(!blocked.pipe.releasePending() && !blocked.sink.flags && blocked.sink.ups==1);
}
void delivery() {
    for(unsigned n=1;n<=8;++n) {
        Rig r;r.down();
        r.sink.block=n;
        assert(!r.force(0,3500) && !r.pipe.writer() && r.pipe.releasePending());
        ++r.lease.generation;
        for(unsigned j=1;j<n;++j)assert(!r.start() && r.pipe.releasePending());
        assert(r.start() && !r.pipe.releasePending() && r.sink.ups==1 && !r.sink.flags);
        assert(r.frame(1000) && !r.sink.flags && !r.pipe.writer());
    }
    Rig r;assert(r.start());r.entry();
    r.sink.block=1;
    assert(r.force(1200,2700) && !r.frame(3000) && !r.pipe.active());
    assert(!r.pipe.releasePending() && !r.sink.sent && !r.pipe.writer());
    ++r.lease.generation;r.down();
    r.lease.clockHz/=2;
    assert(!r.pipe.service(2,r.lease,4000) && !r.sink.flags);
}
void pendingOpen() {
    for(uint64_t high:{uint64_t(3),UINT64_MAX})for(bool drained:{false,true}) {
        Rig r;r.down();
        const auto former=r.lease;
        r.lease.generation=high;
        r.sink.block=1;
        assert(!r.start() && r.pipe.releasePending() && !r.pipe.active());
        if(drained) {
            assert(!r.pipe.service(former.generation,former,4000));
            assert(!r.pipe.releasePending());
        }
        const auto calls=r.sink.attempts;
        --r.lease.generation;
        assert(!r.start() && !r.pipe.active() && calls==r.sink.attempts);
        r.lease.generation=high;
        assert(r.start() && r.sink.ups==1 && !r.sink.flags && !r.pipe.releasePending());
        assert(!r.start() && r.pipe.active());
        r.lease.generation=0;
        assert(!r.start() && r.pipe.active());
    }
}
void masks() {
    Rig r;r.down();
    PenPalm policy;
    const PalmCalibration cal{1024,1024,4000,20000,15000,true,1};
    PalmContact hands[]={{1,int(r.sink.x),int(r.sink.y),4096,true},
                         {2,int(r.sink.x),int(r.sink.y),123,true}};
    assert(policy.frame(hands,2,false,3500,r.pipe.writer(),cal)==1);
    assert(r.force(0,4000));
    assert(policy.frame(hands,2,false,4100,r.pipe.writer(),cal)==1);
    hands[0].tracking=3;
    assert(!policy.frame(hands,2,false,4200,r.pipe.writer(),cal));
}

void extremes() {
    unsigned total=0;
    for(auto mode:{Hpp3Mode::Raw12,Hpp3Mode::Raw14}) {
        const unsigned max=mode==Hpp3Mode::Raw12?4095:16382;
        for(unsigned raw=0;raw<=max+1;++raw) {
            Rig r;
            auto cfg=setup;cfg.mode=mode;
            assert(r.start(cfg));r.entry();
            assert(r.force(raw,2700) && r.frame(3000));
            const unsigned expected=raw>max?0:Hpp3Tip::curve(uint16_t(mode==Hpp3Mode::Raw12?raw:raw/4));
            assert(r.sink.pressure==expected && bool(r.pipe.writer())==bool(expected));
            assert(r.pipe.disconnect(1) && !r.sink.flags);
            ++total;
        }
    }
    for(auto panel:{PenPitch::Boe,PenPitch::Csot})
        for(unsigned row=0;row<40;++row)for(unsigned col=0;col<60;++col) {
            Rig r;auto cfg=setup;cfg.panel=panel;
            assert(r.start(cfg));
            r.build(row,col);
            assert(r.frame(1000) && r.frame(2000) && r.force(2000,2700) && r.frame(3000));
            const bool inside=row>=5 && row<35 && col>=6 && col<54;
            assert(r.sink.flags==(inside?3u:2u));
            assert(!r.pipe.frame(1,r.lease,{Read::Complete,r.wire,2999,1},{},3300));
            r.wire[91]^=1;
            assert(r.frame(4000) && !r.sink.flags && !r.pipe.writer());
        }
    std::printf("%u pressure cases, 4800 panel anchors and corruptions\n",total);
}
} // namespace
int main() {
    static_assert(sizeof(PenPipeline<Sink>)<1024);
    setupAndLoss();ordered();scaledHover();slotOrder();interruptedStroke();
    continuousStroke();clockWrap();
    pressureAcrossLift();sameCaptureWithdrawal();sameCaptureTipLift();
    lateZeroAndPalm();delivery();pendingOpen();masks();extremes();
    std::puts("PASS independent proximity, contact, release retry, epoch separation and palm admission");
}
