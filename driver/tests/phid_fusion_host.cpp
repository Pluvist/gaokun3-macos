// SPDX-License-Identifier: BSD-2-Clause-Patent
// clang++ -std=c++17 tests/phid_fusion_host.cpp -o phid_fusion_host
#include "../board/gaokun3/native/GaokunPenReport.h"
#include "../board/gaokun3/native/GaokunPenFusion.h"
#include <cassert>
#include <cstdio>

namespace {
using namespace gkpen;

// Each point is from a current PenEvents batch, in order. The caller's
// tip decision remains independent of a nonzero fused pressure.
void encode(PenReport &r,PenPoint p,bool confirmed) {
    PenSample sample{p.x,p.y,p.inRange,p.inRange,confirmed && p.tip()};
    sample.setNormalizedPressure16(p.pressure,p.inRange);
    assert(r.update(sample));
}

void expect(const PenReport &r,unsigned flags,unsigned x,unsigned y,unsigned pressure) {
    const auto &b=r.bytes;
    assert(b[0]==1 && b[1]==flags);
    assert(b[2]+256u*b[3]==x && b[4]+256u*b[5]==y && b[6]+256u*b[7]==pressure);
}

void pressureScale() {
    PenFusion f{};
    PenReport r{};
    // Model conversion precedes fusion. EGoTouchRev PenPressurePacketParser
    // divides known 14-bit samples by four before exposing 0..4095.
    assert(!f.restart(1,0,{9000,12000,4095}).count);
    for(unsigned force=0;force<=4095;++force) {
        const FusionTime t{1,force,force};
        assert(!f.pressure(t,uint16_t(force)).count);
        const auto e=f.position(t,{0xffff,0x8000,true,true});
        assert(e.count==1);
        encode(r,e.points[0],true);
        expect(r,force?3:2,65535,32768,force);
    }
    PenSample s{7,8,true,true,true};
    for(int32_t i=0;i<=65535;++i) {
        s.setNormalizedPressure16(i,true);
        assert(r.update(s));
        expect(r,i>=16?3:2,7,8,unsigned(i)/16);
    }
    const int32_t bad[]={-1,INT32_MIN,65536,INT32_MAX};
    for(int32_t i:bad) {
        s.setNormalizedPressure16(65535,true);
        assert(r.update(s));
        s.setNormalizedPressure16(i,true);
        assert(!s.pressureValid && !s.pressure && r.update(s));
        expect(r,2,7,8,0);
    }
    s.setNormalizedPressure16(65535,false);
    assert(!s.pressureValid && !s.pressure && r.update(s));
    expect(r,2,7,8,0);
}

void lifecycle() {
    PenFusion f{};
    PenReport r{};
    constexpr PenPosition a{0,65535,true,true}, b{65535,0,true,true};
    // Synthetic ages. Alternate 3040/5290 us as in EGoTouchRev's slave
    // interrupt measurements, without deriving validity from that timing.
    constexpr FusionLimits limits{9000,12000,4095};
    auto one=[&](PenEvents e,bool confirmed) {
        assert(e.count==1);
        encode(r,e.points[0],confirmed);
    };
    assert(!f.position({1,0,0},a).count);
    assert(!f.restart(1,0,limits).count);
    assert(!f.pressure({1,0,0},4095).count);
    expect(r,0,0,0,0);
    one(f.position({1,3040,3040},a),false);
    expect(r,2,0,65535,0); // no confirmed tip
    one(f.position({1,8330,8330},b),true);
    expect(r,3,65535,0,4095);
    assert(!f.poll(1,12000).count);
    one(f.poll(1,12001),true);
    expect(r,2,65535,0,0); // stale force, position still fresh
    assert(!f.pressure({1,13000,13000},2048).count);
    one(f.position({1,16660,16660},a),true);
    expect(r,3,0,65535,2048);
    const auto pair=f.position({1,26000,26000},b);
    assert(pair.count==2);
    encode(r,pair.points[0],true);
    expect(r,0,0,65535,0); // old position expires before new hover
    encode(r,pair.points[1],true);
    expect(r,2,65535,0,0);
    assert(!f.pressure({1,27000,27000},4095).count);
    one(f.position({1,28000,28000},b),true);
    expect(r,3,65535,0,4095);
    one(f.position({1,29000,29000},{1,2,true,false}),true);
    expect(r,0,65535,0,0); // unverified geometry
    assert(!f.restart(2,0,limits).count);
    assert(!f.pressure({1,30000,30000},4095).count);
    one(f.position({2,0,0},a),true);
    expect(r,2,0,65535,0);
    one(f.disconnect(2),false);
    expect(r,0,0,65535,0);
    assert(!r.release());
}
}

int main() {
    pressureScale();
    lifecycle();
    std::puts("phid: fusion pressure scale, timing and lifts passed");
}
