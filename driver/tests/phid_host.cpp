// SPDX-License-Identifier: BSD-2-Clause-Patent
// clang++ -std=c++17 tests/phid_host.cpp -o phid_host
#include "../board/gaokun3/native/GaokunPenReport.h"
#include <cassert>
#include <cstdio>
#include <cstring>

namespace {
// Independent HID 1.11 short-item walk. Permit exactly the input usages
// below (HID Usage Tables, Generic Desktop and Digitizers), in one stylus.
struct Field {
    unsigned page, usage, offset, bits, maximum;
};
constexpr Field expected[]={
    {13,0x42, 0, 1,    1}, // Tip Switch
    {13,0x32, 1, 1,    1}, // In Range
    { 1,0x30, 8,16,65535}, // X
    { 1,0x31,24,16,65535}, // Y
    {13,0x30,40,16, 4095}  // Tip Pressure
};

void descriptor() {
    const auto &d=gkpen::kPenDescriptor;
    unsigned page=0,minimum=1,maximum=0,size=0,count=0,reportId=0;
    unsigned usage[2]={},local=0,depth=0,collections=0,offset=0,fields=0;
    for(unsigned i=0;i<sizeof(d);) {
        const unsigned tag=d[i++];
        const unsigned n=(tag&3)==3?4:tag&3;
        assert(n<=sizeof(d)-i);
        unsigned v=0;
        for(unsigned j=0;j<n;++j)v|=unsigned(d[i++])<<(8*j);
        assert(n || tag==0xc0);
        switch(tag&0xfc) {
        case 0x04: page=v; break;
        case 0x14: minimum=v; break;
        case 0x24: maximum=v; break;
        case 0x74: size=v; break;
        case 0x84:
            assert(!reportId && !offset && n==1 && v==1);
            reportId=v;
            break;
        case 0x94: count=v; break;
        case 0x08:
            assert(local<2 && n<=2);
            usage[local++]=v;
            break;
        case 0xa0: // Collection
            assert(page==13 && n==1 && local==1 && depth==collections);
            if(!depth)assert(v==1 && usage[0]==2); // Pen application
            else assert(depth==1 && v==0 && usage[0]==0x20); // physical stylus
            ++collections;
            ++depth;
            local=0;
            break;
        case 0xc0:
            assert(!n && depth && !local);
            --depth;
            break;
        case 0x80: // Input
            assert(depth==2 && reportId==1 && !minimum);
            if(v&1) {
                assert(v==3 && !local && offset==2 && size==6 && count==1);
                offset+=6;
                break;
            }
            assert(v==2 && count && local==count);
            for(unsigned j=0;j<count;++j) {
                assert(fields<5);
                const Field &f=expected[fields++];
                assert(page==f.page && usage[j]==f.usage && offset==f.offset);
                assert(size==f.bits && maximum==f.maximum);
                offset+=size;
            }
            local=0;
            break;
        default: assert(false); // no outputs, features or extra global state
        }
    }
    assert(!depth && !local && collections==2 && fields==5 && offset==56);
    assert(1+offset/8==sizeof(gkpen::PenReport{}.bytes));
}

using gkpen::PenReport;
using gkpen::PenSample;

void check(const PenReport &r,unsigned flags,unsigned x,unsigned y,unsigned p) {
    // Check every byte, including the ID and all padding, without using
    // any field masks, constants or packing routines from the encoder.
    const uint8_t want[]={1,uint8_t(flags),uint8_t(x),uint8_t(x/256),
                          uint8_t(y),uint8_t(y/256),uint8_t(p),uint8_t(p/256)};
    static_assert(sizeof(want)==sizeof(r.bytes));
    assert(!std::memcmp(r.bytes,want,sizeof(want)));
}

void transitions() {
    PenReport r{};
    assert(!r.release() && !r.update({}));
    check(r,0,0,0,0);
    PenSample s{0x1234,0xabcd,false,true,true,0xabc,true};
    assert(!r.update(s)); // pressure without position
    check(r,0,0,0,0);
    s.positionValid=true;
    assert(r.update(s));
    check(r,3,0x1234,0xabcd,0xabc);
    s.tipDown=false;
    s.x=65535;
    assert(r.update(s)); // lift to hover, with stale nonzero pressure
    check(r,2,65535,0xabcd,0);
    s.tipDown=true;
    assert(r.update(s));
    s.pressureValid=false;
    assert(r.update(s)); // pressure stream lost mid-stroke
    check(r,2,65535,0xabcd,0);
    s.pressureValid=true;
    assert(r.update(s));
    s.inRange=false;
    s.x=s.y=0;
    assert(r.update(s)); // out of proximity, retain last good point
    check(r,0,65535,0xabcd,0);
    assert(!r.update(s) && !r.release());
    s.inRange=true;
    assert(r.update(s));
    check(r,3,0,0,0xabc); // origin is valid
    assert(r.release()); // explicit stop
    check(r,0,0,0,0);
}

void boundaries() {
    PenReport r{};
    const PenSample down{321,456,true,true,true,4095,true};
    const int32_t invalid[]={INT32_MIN,-1,65536,INT32_MAX};
    for(int32_t value:invalid) {
        for(int axis=0;axis<2;++axis) {
            auto bad=down;
            (axis?bad.y:bad.x)=value;
            assert(r.update(down) && r.update(bad));
            check(r,0,321,456,0);
            assert(!r.update(bad));
        }
    }
    auto lost=down;
    lost.positionValid=false;
    lost.x=999;
    assert(r.update(down) && r.update(lost));
    check(r,0,321,456,0);

    const int32_t pressures[]={INT32_MIN,-1,0,1,4095,4096,16382,65535,INT32_MAX};
    for(int32_t p:pressures) {
        for(unsigned mask=0;mask<16;++mask) {
            assert(r.update(down));
            PenSample s{7,8,bool(mask&1),bool(mask&2),bool(mask&4),p,bool(mask&8)};
            assert(r.update(s));
            if((mask&3)!=3)check(r,0,321,456,0);
            else if(mask==15 && p>=1 && p<=4095)check(r,3,7,8,unsigned(p));
            else check(r,2,7,8,0);
        }
    }
    for(int32_t i=0;i<=65535;++i) {
        const int32_t p=i%4096;
        assert(r.update({i,65535-i,true,true,true,p,true}));
        check(r,p?3:2,unsigned(i),unsigned(65535-i),unsigned(p));
    }
}
}

int main() {
    descriptor();
    transitions();
    boundaries();
    std::puts("phid: Pen/Stylus descriptor, binary reports, lifts and ranges passed");
}
