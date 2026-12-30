// SPDX-License-Identifier: BSD-2-Clause-Patent
// External xHCI handoff and endpoint resume. No hardware access.
#include "GaokunUsbLink.h"
#include "GaokunXhci.h"
#include <cassert>
#include <cstdio>
#include <cstring>

using namespace gaokun::xhci;

static void checkResume(uint32_t ps) {
    const unsigned speed=(ps>>10)&15, pls=(ps>>5)&15;
    const bool suspended=(ps&kPortPp) && (ps&kPortCcs) && (ps&kPortPed) && pls==3 &&
                         !(ps&((1u<<31)|kPortPr|(1u<<3)));
    const bool usb2=suspended && speed>=1 && speed<=3;
    const bool usb3=suspended && (speed==4 || speed==5);
    const uint32_t u0=(ps&kPortPreserveMask)|(1u<<16);
    unsigned writes=0, waits=0;
    const bool resumed=gkusb::resumeUsb2IfU3(ps,[&](uint32_t bits) {
        assert(usb2 && writes==waits && bits==(writes ? u0 : u0|(15u<<5)));
        ++writes;
    },[&](unsigned ms) {
        assert(usb2 && writes==waits+1 && ms==(waits ? 2u : 20u));
        ++waits;
    },[&] { assert(waits==1 && writes==1); return ps|(15u<<5); });
    assert(resumed==usb2 && writes==(usb2 ? 2u : 0u) && waits==writes);
    writes=0;
    const bool ss=gkusb::resumeSuperSpeedIfU3(ps,[&](uint32_t bits) {
        assert(usb3 && bits==u0);
        ++writes;
    });
    assert(ss==usb3 && writes==unsigned(usb3));
}

struct Bus {
    uint32_t address;
    uint32_t initial[2]={0x2a0,0x2a0}, final[2]={0x2a0,0x2a0}; // powered, RxDetect
    unsigned samples=0, resets=0, pendingAfter=UINT32_MAX;
    uint32_t base() const {return address;}
    bool clocked() const {return true;}
    void resetHalted() {++resets;}
    void pauseMs() {}
    uint32_t read32(uint32_t off) {
        switch(off) {
        case kDwcGctl: return 1u<<12;
        case kDwcSnpsId: return kDwcSnps3110;
        case kRegCapLength: return 0x01100020;
        case kRegHcsParams1: return 0x02000340;
        case kRegHcsParams2: return 0x140000f1;
        case kRegHccParams1: return kSpecC0.expectedHccParams1;
        case kRegDbOff: return kDbBase;
        case kRegRtsOff: return kRtBase;
        case kRegPageSize: return 1;
        case kRegUsbSts: return kStsHch | (samples>=pendingAfter ? kStsPcd : 0);
        case (kSpecC0.expectedHccParams1>>16)*4: return 0x01000001;
        case portscOff(1): return samples ? final[0] : initial[0];
        case portscOff(2): return samples++ ? final[1] : initial[1];
        default: return 0;
        }
    }
};

static void checkHandoff(ControllerId id, unsigned port) {
    auto expect=[&](uint32_t first,uint32_t second,bool request,const char *result,
                    unsigned pendingAfter=UINT32_MAX) {
        Bus bus{specFor(id).base};
        bus.pendingAfter=pendingAfter;
        bus.initial[port]=first;
        bus.final[port]=second;
        PortCheck out{};
        assert(!strcmp(handoff(id,bus,request,out),result));
        assert(out.issued==(!strcmp(result,"reset")) && bus.resets==unsigned(out.issued));
    };
    constexpr unsigned idle=0x2a0;
    expect(idle,idle,true,"reset");
    expect(idle,idle,false,"observed",0);
    expect(idle,idle,true,"occupied",0);
    expect(idle,idle,true,"changed",1); // new PCD even if both snapshots look idle
    for(unsigned change=kPortCsc;change<=kPortCec;change<<=1) {
        expect(idle|change,idle|change,true,"occupied");
        expect(idle,idle|change,true,"changed");
    }
    expect(0x0e000663,idle,false,"observed");
    expect(idle,0x280,true,"changed"); // RxDetect -> Disabled during recheck
    constexpr unsigned busy[]={0x0e000663u,0x260u,0x3e0u,0x2e0u,0x2a8u,0x2b0u,0x800002a0u};
    for(unsigned ps : busy) {
        expect(ps,idle,true,"occupied");
        expect(idle,ps,true,"changed");
    }
}

int main() {
    for(unsigned ps=0;ps<=65535;++ps) {
        checkResume(ps);
        checkResume(ps|0x0efe0000u); // wake enables and latched change bits
        checkResume(ps|0x80000000u); // warm reset
    }
    for(unsigned port=0;port<2;++port) {
        checkHandoff(ControllerId::C0,port);
        checkHandoff(ControllerId::C1,port);
    }
    puts("PASS external USB resume and hotplug during xHCI handoff");
}
