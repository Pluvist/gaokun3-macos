// SPDX-License-Identifier: BSD-2-Clause-Patent
// The generated include is the same hook compiled into the M7 bundle.
#include <atomic>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include "../gpu/native/GaokunPresentProof.h"

static std::atomic<uint64_t> gNmCaUpdateBeganNs{1000000000};
static uint32_t panel;
static uint32_t nm_v2_ca_panel_hz(uint64_t) { return panel; }
static double next(bool gkLiveRate,uint64_t nowNs,double grid,unsigned hz=60) {
    const double refresh=1.0/double(hz);
#include "ca_wake.inc"
}

static void checkSubmitDelay() {
    using namespace gkproof;
    constexpr uint64_t t=1000000, address=0x20000000;
    constexpr Request q{35,address};
    Handoff h{};
    Lease lease{};
    assert(!lease.left(t) && lease.arm(t,90));
    assert(!lease.left(t-1) && lease.left(t+89999999)==1 && !lease.left(t+90000000));
    assert(!h.begin(q,7,t,Handoff::maxGuardUs+1) && !h.active());
    for(unsigned limit : {1u,500u,1500u,4000u,Handoff::maxGuardUs}) {
        assert(h.begin(q,7,t,limit) && h.active()==q.fence);
        assert(!h.begin({37,address},8,t+1) && h.guardUs==limit);
        for(unsigned offset : {0u,4000u,31000u,31999u,32000u,36000u}) {
            const auto start=t+offset;
            for(unsigned i=0;i<=Handoff::maxGuardUs+200;i++) {
                const auto left=h.guardLeft(start,start+i,Handoff::maxGuardUs);
                assert(left<=limit && left<=h.remaining(start+i));
                assert((left!=0)==(i<limit && i+offset<Handoff::budget));
                assert(!h.guardLeft(start,start+i,0));
                assert(h.guardLeft(start,start+i,40)<=40);
            }
            assert(!h.guardLeft(start,start-1,limit));
        }
        assert(h.end(0,0,0)==Handoff::Expired && !h.guardUs && !h.active());
        assert(h.end(35,7,address)==Handoff::Empty);
        for(unsigned i=0;i<4;i++) {
            assert(h.begin(q,7,t,limit));
            assert(h.end(i==0?36:35,i==1?8:7,i==2?address+4096:address)==
                   (i==3?Handoff::Queued:Handoff::Different));
            assert(!h.guardUs && !h.active());
        }
        assert(h.begin(q,7,t));
        assert(!h.guardLeft(t,t,limit) && h.remaining(t)==Handoff::budget);
        assert(h.end(35,7,address)==Handoff::Queued);
    }
    Stream stream{};
    for(unsigned i=0;i<10;i++)assert(!stream.regular(t+i*30000,5+i,9,true));
    for(unsigned i=1;i<5;i++)assert(!stream.regular(t+(9+i)*30000,14+2*i,9,true));
    assert(stream.regular(t+14*30000,24,9,true));
    assert(!stream.regular(t+15*30000,26,10,true));
    assert(!stream.regular(t+16*30000,28,10,false));
    puts("PASS bounded synchronous pacing, independent grant deadline and unchanged stream veto");
}

int main() {
    checkSubmitDelay();
    constexpr uint64_t target=0x20000000, start=1000000000;
    using gkproof::Writes;
    Writes frame{};
    assert(!frame.target());
    frame.note(target,start);
    frame.note(target,start);
    assert(frame.target()==target && frame.update==start);
    assert(Writes::current(frame.update,start,start+149999999));
    assert(!Writes::current(frame.update,start,start+150000000));
    assert(!Writes::current(frame.update,start,start-1));
    assert(!Writes::current(frame.update,start+1,start+4));
    assert(!Writes::current(0,0,1));
    for (unsigned i=0; i<3; ++i) {
        auto mixed=frame;
        if (i==0) mixed.note(0);
        if (i==1) mixed.note(target,start+1);
        if (i==2) mixed.note(target+4096,start);
        mixed.note(target,start);
        assert(!mixed.target());
    }
    puts("PASS compositor update timestamp, RT handoff and mixed capture veto");
    const auto close=[](double a,double b){return std::abs(a-b)<1e-9;};
    for(unsigned hz : {60u,120u,60u}) {
        panel=hz;
        const auto due=1.0+1.0/hz-0.0005;
        assert(close(next(true,1000000000,2),due));
        assert(next(true,1000000000,1.001)==1.001);
        assert(next(true,1000000000,0)==0);
        assert(next(true,2000000001,3)==3);
        assert(close(next(true,1100000000,2),1.1));
        if(hz==120) {
            assert(next(false,1000000000,2)==2);
            assert(close(next(true,1008000000,2),1.0+1.25/120+0.001));
        } else {
            for(uint64_t t=1000000000;t<1050000000;t+=10000)
                assert(next(true,t,2)==next(false,t,2));
        }
    }
    for(unsigned bad : {0u,30u,59u,241u,UINT32_MAX}) {
        panel=bad;
        assert(close(next(true,1000000000,2),1.0+1.0/60-0.0005));
    }
    gNmCaUpdateBeganNs=0;
    assert(next(true,1000000000,2)==2);
    puts("PASS NativeMetal #95 actual live-rate hook: 60/120/60, M6 fallback, empty/stale clock");
}
