// SPDX-License-Identifier: BSD-2-Clause-Patent
// Cross-interface host contracts only. Nothing here is a registered input owner.
#include "GaokunPenFusion.h"
#include "GaokunPenMap.h"
#include "GaokunPenPalm.h"
#include "GaokunPenReport.h"
#include "Himax/GaokunPenTransport.h"

namespace integration {
using namespace gkpen;
constexpr FusionLimits limits{50,20,4095}; // synthetic microseconds and known model
constexpr PenPosition a{0,65535,true,true}, b{65535,0,true,true};
constexpr uint8_t full[]={0x55,7,9,255,15,255,15,255,15,255,15};
static_assert(spi20::wireBytes==PenWire::frameBytes);

void none(PenEvents e){assert(!e.count);}
PenPoint one(PenEvents e){
    assert(e.count==1);
    return e.points[0];
}
unsigned le(const uint8_t *p){return p[0]+256u*p[1];}
// Only inspect an accepted report with four identical known model values.
// This fixture does not select among conflicting raw IF0 slots.
uint16_t accepted(GaokunStylus *s,unsigned count){
    assert(s && s->accepted==count && s->input->length==gkpen::minBytes);
    const auto *p=s->input->bytes;
    assert(p[0]==reportId && le(p+3)==le(p+5) && le(p+5)==le(p+7) && le(p+7)==le(p+9));
    return uint16_t(le(p+3));
}
PenReport encode(PenReport r,PenPoint p,bool independentlyConfirmed){
    PenSample v{p.x,p.y,p.inRange,p.inRange,independentlyConfirmed && p.tip()};
    v.setNormalizedPressure16(p.pressure,p.inRange);
    assert(r.update(v));
    return r;
}
void handoff(){
    IOService parent,other;
    Device aux(0,parent),next(0,other),cover(2,parent);
    aux.start();cover.start();
    PenFusion fusion;
    PenReport committed{};
    none(fusion.restart(1,0,limits));
    aux.usb.complete(0,full,sizeof full);
    const auto captured=accepted(aux.c.stylus,1);
    none(fusion.pressure({1,2,3},captured));
    cover.usb.complete(0,key,sizeof key);
    assert(cover.c.hid->down && committed.bytes[1]==0);
    const auto point=one(fusion.position({1,3,4},a));
    const auto hover=encode(committed,point,false);
    assert(hover.bytes[1]==2 && le(hover.bytes+6)==0);
    committed=encode(committed,point,true);
    assert(committed.bytes[1]==3 && le(committed.bytes+6)==4095);
    aux.c.stylus->reject=true;
    aux.usb.complete(0,zero,sizeof zero);
    // The mock input buffer already contains the rejected bytes. Neither its
    // contents nor its lifetime can substitute for a successful delivery.
    assert(aux.c.stylus->accepted==1 && !aux.c.stylus->lastZero && le(aux.c.stylus->input->bytes+9)==0);
    none(fusion.poll(1,22));
    auto up=one(fusion.poll(1,23));
    assert(up.inRange && !up.tip() && up.y==65535);
    // Simulate a rejected digitizer lift. Commit only on success and retain
    // a separate immutable retry report, even though fusion emitted it once.
    const auto retry=encode(committed,up,true);
    assert(committed.bytes[1]==3 && retry.bytes[1]==2);
    none(fusion.poll(1,24));
    committed=retry;
    aux.usb.deferredAbort=true;
    next.start();
    const auto leave=one(fusion.restart(2,0,limits));
    committed=encode(committed,leave,false);
    assert(committed.bytes[1]==0 && le(committed.bytes+4)==65535);
    aux.stop();
    aux.usb.abort();
    none(fusion.pressure({1,2,500},captured));
    none(fusion.disconnect(1));
    assert(!one(fusion.position({2,1,1},b)).tip());
    next.usb.complete(0,full,sizeof full);
    none(fusion.pressure({2,2,2},accepted(next.c.stylus,1)));
    assert(one(fusion.position({2,3,3},b)).tip());
    next.usb.failures=1;
    next.usb.complete(0,zero,sizeof zero);
    assert(next.c.stylus->inactive);
    assert(!one(fusion.pressure({2,4,4},accepted(next.c.stylus,2))).tip());
    assert(!one(fusion.disconnect(2)).inRange);
    none(fusion.position({2,5,5},a));
    assert(cover.c.hid->down); // independent keyboard
}
void clocks(){
    for(auto config:{FusionLimits{0,1,1},FusionLimits{1,0,1},FusionLimits{1,1,0}}){
        PenFusion f;
        none(f.restart(1,0,config));
        none(f.pressure({1,1,1},1));
        none(f.position({1,1,1},a));
    }
    for(unsigned age=0;age<=64;++age)for(unsigned delay=0;delay<=64;++delay){
        PenFusion f;
        constexpr uint64_t base=(uint64_t(1)<<32)-3;
        none(f.restart(1,base,limits));
        none(f.pressure({1,base,base},4095));
        const uint64_t sample=base+age;
        const auto e=f.position({1,sample,sample+delay},a);
        if(delay>limits.positionAgeUs)none(e);
        else assert(one(e).tip()==(age+delay<=limits.pressureAgeUs));
    }
    PenFusion f;
    none(f.restart(7,100,limits));
    none(f.pressure({7,99,100},4095)); // pre-generation
    none(f.pressure({7,105,101},4095)); // future
    assert(!one(f.position({7,101,101},a)).tip());
    none(f.pressure({7,102,102},1024));
    none(f.pressure({7,106,106},4095));
    const auto old=one(f.position({7,103,107},b));
    assert(old.tip() && (old.pressure>>4)==1024);
    none(f.pressure({7,105,108},0)); // older release cannot erase newer force
    assert(!one(f.pressure({7,106,109},0)).tip()); // same-tick release wins
    none(f.pressure({7,106,109},4095));
    assert(!one(f.position({7,109,110},b)).tip());
    none(f.pressure({7,111,111},4095));
    assert(one(f.position({7,112,112},a)).tip());
    assert(!one(f.pressure({7,113,113},4096)).tip());
    assert(!one(f.position({7,114,114},{4,5,true,false})).inRange);
    none(f.position({7,113,115},b));
    assert(!one(f.position({7,116,116},a)).tip());
    const auto pair=f.position({7,167,167},b);
    assert(pair.count==2 && !pair.points[0].inRange && pair.points[0].x==a.x);
    assert(pair.points[1].inRange && !pair.points[1].tip() && pair.points[1].x==b.x);
    assert(!one(f.poll(7,166)).inRange); // clock regressed, epoch disabled
    none(f.restart(7,0,limits));
    none(f.position({7,168,168},a));
    none(f.restart(8,0,limits));
    assert(!one(f.position({8,0,0},a)).tip());
}
void geometry(){
    using Status=TipCandidate::Status;
    assert(!mapTipLandscape({Status::Candidate,0,0},PenPitch::Unknown).valid);
    for(auto panel:{PenPitch::Boe,PenPitch::Csot}){
        for(unsigned x:{0u,1u,40959u,40960u,65535u})for(unsigned y:{0u,1u,61439u,61440u,65535u}){
            const auto pt=mapTipLandscape({Status::Candidate,uint16_t(x),uint16_t(y)},panel);
            assert(pt.valid==(x<40960 && y<61440));
            if(!x && !y)assert(pt.x==65535 && pt.y==65535);
            assert(!mapTipLandscape({Status::Ambiguous,uint16_t(x),uint16_t(y)},panel).valid);
        }
    }
    for(int bad:{INT32_MIN,-1,65536,INT32_MAX}){
        PenReport r{};
        assert(r.update({65535,1,true,true,true,4095,true}));
        assert(r.update({bad,1,true,true,true,4095,true}));
        assert(!r.bytes[1] && le(r.bytes+2)==65535 && le(r.bytes+6)==0);
        assert(!r.release());
    }
    PalmCalibration c{65535,65535,1,50,20,true,8};
    const PalmContact contact{7,65535,65535,65535,true};
    for(unsigned mode=0;mode<8;++mode){
        PalmPen p{65535,65535,101,100,true,true,true,true,8};
        PenPalm palm;
        if(mode==1)p.generation=7;
        if(mode==2)p.tipVerified=false;
        if(mode==3)p.tipUs=102;
        if(mode==4)p.tipUs=99;
        if(mode==5)p.positionVerified=false;
        if(mode==6)p.inRange=false;
        const auto result=palm.frame(&contact,1,false,120,mode==7?nullptr:&p,c);
        assert(result==(mode==0));
        assert(palm.frame(nullptr,0,true,121,nullptr,c)==0);
        assert(palm.frame(&contact,1,false,122,nullptr,c)==0);
    }
}
struct FakeReader {
    spi20::Peer lease{11,0x83121a00U,12000000,20,0,0,true,true};
    unsigned calls=0;
    spi20::Edge takeEdge(){return {11,10,1000};}
    spi20::Peer peer(){return lease;}
    uint64_t nowUs(){return calls?300:10;}
    spi20::Completion transfer(uint64_t,const uint8_t *,uint8_t *,size_t n,uint64_t){
        ++calls;
        ++lease.generation; // cancellation before synchronous completion
        return {spi20::Completion::Done,n};
    }
};
void readiness(){
    uint8_t rx[spi20::wireBytes]{};
    for(unsigned mode=0;mode<7;++mode){
        FakeReader r;
        if(mode==0)r.lease.acquired=false;
        if(mode==1)r.lease.cascadeReady=false;
        if(mode==2)r.lease.bus=0;
        if(mode==3)r.lease.generation=12;
        if(mode==4)r.lease.clockHz=0;
        if(mode==5)r.lease.clockHz=12000001;
        const auto read=spi20::readFrame(r,rx);
        assert(read.status==spi20::Read::PeerUnavailable && !read.wire && r.calls==(mode==6));
    }
    assert(!estimateTip(PenWire::parse(nullptr,0)).valid());
    assert(!estimateTip(PenWire::parse(rx,sizeof rx)).valid());
}
void run(){
    handoff();
    clocks();
    geometry();
    readiness();
    std::puts("PASS live pen contracts: IF0/IF2 epochs, 4225 timing pairs, tip gate, report retry, mapping, palm and peer loss");
}
}
