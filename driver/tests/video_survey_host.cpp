// SPDX-License-Identifier: GPL-2.0-only
// No write operation is available on these test buses.
#include "GaokunVideoSurvey.h"
#include <cassert>
#include <cstdio>
#include <cstring>

using namespace gaokun::video;
namespace {
struct ReadBus {
    enum Space { Global, Bank, Wrapper } space;
    unsigned mapped=0, reads=0, bank=0;
    uint32_t missing=UINT32_MAX;
    bool race=false;
    uint32_t firmwareAttr=0x1f300;
    bool map(uint32_t pa, uint32_t bytes) {
        ++mapped;
        if (space==Global) assert(pa==kAppsSmmuBasePa && bytes==kAppsSmmuGrSize);
        if (space==Wrapper) assert(pa==kIrisBasePa && bytes==kIrisSize);
        if (space==Bank) {
            bank=(pa-kAppsSmmuBasePa-kAperture/2)/4096;
            assert((bank==120 || bank==102) && bytes==4096);
        }
        return true;
    }
    uint32_t read(uint32_t off) {
        assert(mapped);
        ++reads;
        if (off==missing) return UINT32_MAX;
        if (space==Global) {
            if (off==0) return 0x230406;
            if (off==0x800+4*171) return race && reads>8 ? 0 : 0x84002a02;
            if (off==0xc00+4*171) return 0x03000078;
            if (off==0x1000+4*120) return firmwareAttr;
            if (off==0x1000+4*102) return 0x20000;
            if (off==0x1800+4*120) return 1;
            assert(off==0x48 || off==0x1800+4*102);
            return 0;
        }
        if (space==Bank) {
            if (bank==120 && off==0x20) return 0x56780000;
            if (bank==120 && off==0x24) return 0x1234;
            assert(off==0 || off==0x58);
            return off==0x58 ? 0x400 : 0;
        }
        assert(off==0xc1000 || (off>=0xc1020 && off<=0xc1034 && !(off&3)));
        return off==0xc1000 ? 1u : off;
    }
};
}

int main() {
    SmmuAudit a{};
    a.ok=true; a.cr0=0x230406;
    a.fw={3,0x03000078,0x84002a02,171};
    a.fwClients=1; a.fwAttr=0x1f300; a.candidateAttr=kFault;
    Snapshot s{};
    s.irisRead=true; s.irisHwVersion=0x60100608; s.irisCorePwrStat=2;
    FirmwareSurvey v{};
    ReadBus gr{ReadBus::Global}, cb{ReadBus::Bank}, wr{ReadBus::Wrapper};
    assert(v.read(1,s,a,gr,cb,wr)==-180 && !gr.mapped);
    s.irisHwVersion=0;
    assert(v.read(4,s,a,gr,cb,wr)==-180 && !gr.mapped);
    s.irisHwVersion=0x60100608;
    assert(!v.read(3,s,a,gr,cb,wr) && v.contextRead && v.candidateRead && !wr.mapped);
    assert(v.ttbr==0x123456780000ULL && !v.count);
    gr.firmwareAttr=a.fwAttr=0x0c;
    assert(!v.read(3,s,a,gr,cb,wr) && v.contextRead && !wr.mapped);
    assert(v.ttbr==0x123456780000ULL && v.fwAttr2==1);
    gr.firmwareAttr=a.fwAttr=0x0d;
    assert(!v.read(3,s,a,gr,cb,wr) && !v.contextRead && !wr.mapped);
    gr.firmwareAttr=a.fwAttr=0x0c;
    a.candidateUsed=true;
    const unsigned prior=cb.mapped;
    assert(!v.read(4,s,a,gr,cb,wr) && !v.candidateRead && cb.mapped==prior+1);
    assert(v.count==6 && v.reset==1 && v.windows[0]==0xc1028 &&
           v.windows[2]==0xc1020 && v.windows[5]==0xc1034);
    char status[512]{};
    assert(v.format(status,sizeof(status),a)>0 && !strstr(status,"56780000"));
    assert(v.format(status,8,a)<0);
    wr.mapped=0;
    a.fwNested=true;
    assert(v.read(4,s,a,gr,cb,wr)==-190 && !v.contextRead && !wr.mapped);
    a.fwNested=false;
    gr.race=true;
    assert(v.read(4,s,a,gr,cb,wr)==-182 && !wr.mapped);
    gr.race=false;
    cb.missing=0;
    assert(v.read(4,s,a,gr,cb,wr)==-185 && !wr.mapped);
    cb.missing=UINT32_MAX;
    wr.missing=0xc1000;
    assert(v.read(4,s,a,gr,cb,wr)==-192 && !v.count);
    wr.missing=0xc1030;
    assert(v.read(4,s,a,gr,cb,wr)==-193 && v.count==4);
    puts("PASS VPU2 read-only firmware routes, clocks, nested context veto and wrapper errors");
}
