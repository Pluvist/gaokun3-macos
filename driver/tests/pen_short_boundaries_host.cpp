// SPDX-License-Identifier: BSD-2-Clause-Patent
// Reusable host-only boundaries for short M-Pencil strokes and IF0 pressure.
#include "GaokunPenFusion.h"
#include "GaokunStylusPressure.h"
#include "GaokunPenPipeline.h"
#include <cassert>
#include <cstdio>
#include <cstring>
using namespace gkpen;
using namespace gkpen::spi20;

constexpr uint8_t descriptor[]={6,10,255,9,3,0xa1,1,0x85,0x55,0x75,8,0x95,10,9,4,0x81,2,0xc0};
constexpr PenSetup setup{PenPitch::Csot,Hpp3Mode::Raw12,20000,15000,true};

void shortStrokes() {
    PenFusion f;
    assert(!f.restart(1,0,{9000,17000,4095}).count);
    uint64_t t=100;
    for (unsigned i=0;i<4096;++i) {
        const uint16_t raw=uint16_t(i);
        assert(!f.pressure({1,t,t},raw).count);
        const auto down=f.position({1,t,t},{uint16_t(i),uint16_t(65535-i),true,true});
        assert(down.count==1);
        const unsigned expected=(uint32_t(raw)*65535u+2047u)/4095u;
        assert(down.points[0].pressure==expected && down.points[0].inRange);
        const auto up=f.pressure({1,t+1,t+1},0);
        assert(up.count==unsigned(raw != 0));
        if (raw) assert(up.points[0].pressure==0 && up.points[0].inRange);
        const auto hover=f.position({1,t+2,t+2},{uint16_t(65535-i),uint16_t(i),true,true});
        assert(hover.count==1 && hover.points[0].pressure==0);
        t+=4;
    }
}

void delayedTailDoesNotInventTip() {
    PenFusion f;
    assert(!f.restart(1,0,{9000,17000,4095}).count);
    const auto hover=f.position({1,100,100},{7,8,true,true});
    assert(hover.count==1 && hover.points[0].pressure==0);
    assert(!f.pressure({1,101,101},2048).count);
    assert(!f.poll(1,102).count);
    const auto down=f.position({1,103,103},{9,10,true,true});
    assert(down.count==1 && down.points[0].pressure==32776);
    assert(f.pressure({1,104,104},0).count==1);
}

void descriptorBounds() {
    PressureDescriptor d;
    assert(d.select(descriptor,sizeof descriptor));
    uint8_t packet[64]={0x55};
    for(unsigned i=1;i<sizeof packet;++i) packet[i]=uint8_t(i);
    unsigned forwarded=0;
    assert(d.deliver(packet,sizeof packet,[&](const uint8_t *p,unsigned n) {
        ++forwarded; assert(p==packet && n==11); return true;
    }));
    assert(forwarded==1);
    packet[0]=0x10; assert(!d.deliver(packet,sizeof packet,[&](const uint8_t *,unsigned){return true;}));
    packet[0]=0x55; assert(!d.deliver(packet,10,[&](const uint8_t *,unsigned){return true;}));
    assert(!d.deliver(packet,65,[&](const uint8_t *,unsigned){return true;}));
}

struct Sink { unsigned sent=0; bool operator()(const uint8_t *,unsigned n) { assert(n==8); ++sent; return true; } };
void generationIsOneShot() {
    Sink sink;
    PenPipeline<Sink> pipe{sink};
    Peer peer{1,0x83121a00U,12000000,20,0,0,true,true};
    assert(!pipe.begin(peer,0,setup,descriptor,sizeof descriptor-1));
    // A failed admission consumes this generation by design. A fresh lease is
    // required before any pressure or position stream can be armed.
    assert(!pipe.active() && !pipe.begin(peer,0,setup,descriptor,sizeof descriptor));
    ++peer.generation;
    assert(pipe.begin(peer,0,setup,descriptor,sizeof descriptor));
    assert(pipe.disconnect(peer.generation));
}

int main() {
    shortStrokes();
    delayedTailDoesNotInventTip();
    descriptorBounds();
    generationIsOneShot();
    std::puts("PASS short-stroke pressure boundaries, descriptor bounds and one-shot lease");
}
