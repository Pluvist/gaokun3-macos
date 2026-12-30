// SPDX-License-Identifier: GPL-2.0-only
#include "GaokunVideoDomain.h"
#include "GaokunVideoSurvey.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <initializer_list>

using namespace gaokun::video;
using D=FirmwareDomain;
namespace {
constexpr unsigned route=0xc00+4*171, id=0x800+4*171;
constexpr uint64_t pool=0x230000000ull;
static uint32_t regs[kAperture/4];
static uint64_t tables[D::poolBytes/8];
unsigned writes=0, routeWrites=0;
uint32_t refused=UINT32_MAX;
bool lostAck=false;
uint32_t &reg(size_t offset) {
    assert(!(offset&3) && (offset<0x2000 || (offset>=D::cb && offset<D::cb+kPage)));
    return regs[offset/4];
}
int r32(void *, size_t off, uint32_t *value) { *value=reg(off); return 0; }
int r64(void *, size_t off, uint64_t *value) {
    *value=reg(off)|(uint64_t(reg(off+4))<<32);
    return 0;
}
int w32(void *, size_t off, uint32_t value) {
    ++writes;
    if (off<0x2000 && off!=D::attr && off!=D::attr+0x800) {
        assert(firmwareRouteWrite(171,off,value));
        ++routeWrites;
    }
    if (off==refused && !lostAck) return 1;
    if (off==D::cb+0x58) reg(off)&=~value;
    else reg(off)=value;
    return off==refused;
}
int w64(void *, size_t off, uint64_t value) {
    assert(off==D::cb+0x20 || off==D::cb+0x28);
    return w32(nullptr,off,uint32_t(value)) || w32(nullptr,off+4,uint32_t(value>>32));
}
const ArmSmmu4KIo io{nullptr,kAperture,r32,r64,w32,w64,[](void *){return 0;}};

struct Wrapper {
    uint32_t val[16]{1}, fail=0;
    bool stuck=false;
    uint32_t read(unsigned at) const {
        assert(at>=0xc1000 && at<=0xc1034 && !(at&3));
        return val[(at-0xc1000)/4];
    }
    void write(unsigned at, uint32_t value) {
        assert(reg(route)==D::target);
        if (at==0xc1000) {
            if (!value) for (auto &w:kFirmwareWindows) assert(read(w.reg)==w.value);
            if (stuck && value) return;
        } else assert(val[0]==1);
        if (at!=fail) val[(at-0xc1000)/4]=value;
    }
};
struct Trial {
    SmmuAudit a{};
    Wrapper hw{};
    BootReport r{};
    D fw{io,a,r,tables,pool};
    Trial() {
        memset(regs,0,sizeof(regs));
        memset(tables,0,sizeof(tables));
        writes=routeWrites=0;
        refused=UINT32_MAX;
        lostAck=false;
        r.separate=true;
        a.ok=true; a.cr0=0x230406; a.fwClients=1;
        a.fwAttr=12; a.candidateAttr=kFault;
        a.fw={3,D::saved,0x84002a02,171};
        reg(0)=a.cr0;
        reg(0x20)=0x7c017ed4; reg(0x24)=0x6000007f; reg(0x28)=0x5111;
        reg(0x1000+4*120)=12; reg(0x1800+4*120)=1;
        reg(id)=a.fw.smr; reg(route)=D::saved;
        reg(D::cb)=0x9ace116; reg(D::attr)=kFault;
    }
    void verifyPool() const {
        auto child=[](uint64_t descriptor)->const uint64_t * {
            assert((descriptor&4095)==3 && descriptor>=pool && descriptor<pool+5*4096);
            return &tables[((descriptor&~4095ull)-pool)/8];
        };
        const auto *l2=child(tables[0]);
        for (unsigned i=1; i<512; ++i) assert(!tables[i]);
        for (unsigned i=0; i<512; ++i) {
            if (i>=3) {assert(!l2[i]); continue;}
            const auto *l3=child(l2[i]);
            for (unsigned j=0; j<512; ++j) {
                unsigned va=(i*512+j)*4096;
                // normal NC, outer-shareable, AF, nG, privileged RW
                assert(l3[j]==(va<kFwRegionSize ? ((kFwRegionPa+va)|0xe03u) : 0));
            }
        }
    }
    void attach() {
        assert(!fw.prepare());
        assert(reg(route)==D::saved && (reg(D::cb)&1));
        assert(!fw.connect(hw));
        assert(reg(route)==D::target && reg(id)==a.fw.smr && routeWrites==1);
        verifyPool();
    }
    void checkClose() {
        assert(fw.finish(hw));
        assert(r.restored && r.canRelease() && !reg(D::cb));
        assert(reg(route)==D::saved && reg(id)==a.fw.smr && reg(D::attr)==kFault && !reg(D::attr+0x800));
        for (auto w:kFirmwareWindows) assert(!hw.read(w.reg));
    }
};
}

// Drive the kit's real small-unmap sequence, not just the large HFI arena
// teardown (which takes the ASID-wide path).
static void testLeafInvalidation() {
    struct Trace { unsigned pages=0, sync=0; } trace;
    ArmSmmu4KIo dma = io;
    dma.cookie=&trace;
    dma.write64=[](void *c, size_t off, uint64_t val) {
        if (!ownsVideoTlbival(kVideoBank,off,val)) return 1;
        auto &t=*static_cast<Trace *>(c);
        assert(!t.sync && val==(uint64_t(kVideoAsid)<<48 | (0x25c00u+t.pages)));
        ++t.pages;
        return 0;
    };
    dma.write32=[](void *c, size_t off, uint32_t val) {
        auto &t=*static_cast<Trace *>(c);
        assert(t.pages==4 && off==kVideoContext+0x7f0 && val==UINT32_MAX);
        ++t.sync;
        return 0;
    };
    dma.read32=[](void *,size_t off,uint32_t *val) {
        assert(off==kVideoContext+0x7f4);
        *val=0;
        return 0;
    };
    ArmSmmu4KRange r{};
    r.iova=0x25c00000; r.bytes=16384;
    ArmSmmu4KProgramResult result{};
    assert(ArmSmmu4KSyncContextTlbPages(&dma,kVideoContext,kVideoAsid,&r,1,2,&result)==ArmSmmu4KSuccess);
    assert(result.tlb_synchronized && trace.pages==4 && trace.sync==1);
    const uint64_t asid=uint64_t(kVideoAsid)<<48;
    const unsigned off=kVideoContext+0x620;
    assert(ownsVideoTlbival(kVideoBank,off,asid|0xdffff));
    assert(!ownsVideoTlbival(kVideoBank,off,asid|0xe0000));
    assert(!ownsVideoTlbival(kVideoBank,off,asid|0x257ff));
    assert(!ownsVideoTlbival(kVideoBank,off,asid|(1ull<<44)|0x25c00));
    assert(!ownsVideoTlbival(kVideoBank,off,0x25c00));
    assert(!ownsVideoTlbival(kVideoBank,off+8,asid|0x25c00));
    assert(!ownsVideoTlbival(kVideoFwCandidate,off,asid|0x25c00));
    assert(ArmSmmu4KSyncContextTlbPages(&dma,kVideoContext,kVideoAsid+1,&r,1,2,&result)==ArmSmmu4KIoError);
    assert(!result.tlb_synchronized && trace.sync==1);
}

static void testStartupHandoff() {
    DmaReport d{};
    assert(!readyForVideoHost(d));
    d.reserved=d.released=true;
    auto &b=d.boot;
    b.separate=b.hwOff=b.restored=true;
    b.version[0]='1';
    b.read=b.written=23;
    b.sessions=2;
    assert(readyForVideoHost(d));
    for (unsigned i=0;i<12;++i) {
        auto bad=d;
        switch (i) {
        case 0: bad.boot.sessions=1; break;
        case 1: bad.boot.read=22; break;
        case 2: bad.boot.version[0]=0; break;
        case 3: bad.boot.live=true; break;
        case 4: bad.boot.restored=false; break;
        case 5: bad.pinned=true; break;
        case 6: bad.fsr=0x80000002; break;
        case 7: bad.boot.fwFault=2; break;
        case 8: bad.gfsr=2; break;
        case 9: bad.boot.separate=false; break;
        case 10: bad.boot.hwOff=false; break;
        case 11: bad.released=false; break;
        }
        assert(!readyForVideoHost(bad));
    }
}

int main() {
    testStartupHandoff();
    testLeafInvalidation();
    assert(!firmwareRouteWrite(kSmmuGroups,0xc00+4*kSmmuGroups,D::saved));
    assert(!firmwareRouteWrite(171,0xc00,D::target) && !firmwareRouteWrite(171,id,D::target));
    assert(!firmwareRouteWrite(171,route,0) && !firmwareRouteWrite(171,route,101));
    for (int i=0;i<3;++i) {
        Trial t;
        FirmwareSurvey s{};
        s.attempted=s.contextRead=s.candidateRead=true; s.count=6; s.fwAttr2=1;
        s.ctl=0xcf0161; s.fsr=0x400; s.ttbr=0x1000; s.reset=1;
        assert(s.idleForChild(t.a));
        s.windows[3]=1; assert(!s.idleForChild(t.a)); s.windows[3]=0;
        s.candidateCtl=1; assert(!s.idleForChild(t.a));
        t.attach();
        assert(!t.fw.start(t.hw) && t.r.live && !t.r.canRelease());
        assert(!t.fw.finish(t.hw) && routeWrites==1);
        assert(t.fw.stop(t.hw));
        t.checkClose();
        assert(routeWrites==2);
    }
    for (int fault=0; fault<=7; ++fault) {
        Trial t;
        if (fault==0) reg(D::cb)|=1;
        if (fault==1) reg(D::cb+0x58)=2;
        if (fault==2) reg(0x804)=0x84002a02;
        if (fault==3) reg(0x1004)=0x30000|(102<<8);
        if (fault==4) reg(id)=0;
        if (fault==5) reg(0x48)=1;
        if (fault==6) reg(0x804)=0x84002a04;
        if (fault==7) reg(0x804)=0x84000100,reg(0xc04)=102;
        assert(t.fw.prepare() && !writes);
    }
    for (const auto &w:kFirmwareWindows) if (w.value) {
        Trial t; t.attach(); t.hw.fail=w.reg;
        assert(t.fw.start(t.hw) && !t.r.live && t.fw.reset(t.hw));
        t.checkClose();
    }
    for (bool lost:{false,true}) {
        Trial t;
        assert(!t.fw.prepare()); refused=route; lostAck=lost;
        assert(t.fw.connect(t.hw)); refused=UINT32_MAX;
        t.checkClose();
    }
    {
        Trial t; t.attach(); assert(!t.fw.start(t.hw)); t.hw.stuck=true;
        assert(!t.fw.stop(t.hw) && !t.fw.finish(t.hw) && t.r.live);
        assert(reg(route)==D::target && (reg(D::cb)&1));
    }
    {
        Trial t; t.attach(); reg(route)=77;
        assert(t.fw.start(t.hw)!=0);
        assert(!t.fw.finish(t.hw) && reg(route)==77 && (reg(D::cb)&1));
    }
    {
        Trial t; t.attach(); t.r.noc=-1;
        assert(!t.fw.finish(t.hw) && !t.r.canRelease() && reg(route)==D::target);
    }
    {
        Trial t; t.attach(); reg(D::cb+0x58)=2;
        assert(!t.fw.finish(t.hw) && reg(route)==D::saved && (reg(D::cb)&1));
    }
    {
        Trial t; reg(D::cb+0x7f4)=1;
        assert(t.fw.prepare() && t.r.retained && !t.fw.finish(t.hw) && !routeWrites);
    }
    puts("VPU2 child domain: 1280 leaves, bounded windows, reset, rollback and ownership OK");
}
