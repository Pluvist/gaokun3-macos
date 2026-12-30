// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "GaokunAdspSwr.h"
#include "GaokunAdspSafe.h"
#include <cassert>
#include <cstdio>
using namespace gaokun::adsp_board;
struct Bus {
    struct {
        unsigned status=0x14;
        uint32_t ids[2]={0x02170222,0x02170221};
        uint32_t r32(unsigned off) {
            if (off==kSwrCompStatus) return 1;
            if (off==kSwrMcpSlvStatus) return status;
            for(unsigned i=1;i<=2;++i) {
                if(off==kSwrSlvDevId1Base+8*i) return ids[i-1];
                if(off==kSwrSlvDevId2Base+8*i) return 2;
            }
            return 0;
        }
        void delay(unsigned) {}
    } mmio;
    bool pa=false;
    unsigned reads=0;
    int readReg(unsigned d,unsigned off,uint8_t *out) {
        assert(d==1||d==2);
        ++reads;
        *out=off==0x3410 ? pa : 0;
        return 0;
    }
};
static uint64_t now=0;
static uint64_t fakeUs() {return now;}
struct Speaker {
    struct Clock {void delay(unsigned us){now+=us;}} mmio;
    uint8_t regs[3][0x4000]{};
    unsigned fail=0;
    int writeReg(unsigned dev,unsigned reg,uint8_t value) {
        if (reg==fail) return -1;
        regs[dev][reg]=value;
        return 0;
    }
    int readReg(unsigned dev,unsigned reg,uint8_t *value) {
        *value=regs[dev][reg];
        return 0;
    }
    int updateReg(unsigned dev,unsigned reg,uint8_t mask,uint8_t v) {
        return writeReg(dev,reg,(regs[dev][reg]&~mask)|(v&mask));
    }
};
static void testPa() {
    Speaker s{};
    uint8_t dev[]={2,1};
    uint32_t samples[8192]{};
    for (auto d:dev) {
        for(auto reg:kWsa883xInit) s.regs[d][reg.reg]=reg.val;
        s.regs[d][0x303d]=0xe2;
        s.regs[d][0x344b]=1;
    }
    PaGuard guard{};
    samples[8000]=1;
    assert(!guard.enable(s,dev,fakeUs,samples) && !guard.enabled);
    samples[8000]=0;
    s.regs[1][0x3416]=1;
    assert(!guard.enable(s,dev,fakeUs,samples) && !guard.enabled);
    s.regs[1][0x3416]=0;guard={};
    assert(guard.enable(s,dev,fakeUs,samples) && guard.enabled==3 && now>=3000);
    assert(guard.stop(s,dev) && guard.muted==3);
    for(auto d:dev) assert(s.regs[d][0x3410]==0 && s.regs[d][0x344b]==0);
    unsigned active[2]{};
    for(unsigned n=0;n<88;++n) for(unsigned j=0;j<480;++j) {
        const int l=tone(n,j,0),r=tone(n,j,1);
        assert(!l||!r);
        assert(l>=-342&&l<=342&&r>=-342&&r<=342);
        active[0]+=l!=0; active[1]+=r!=0;
    }
    assert(active[0] && active[0]==active[1]);
}
static void testLevel() {
    static_assert(SpeakerLevel::rxValue==0xfd && SpeakerLevel::pa==15);
    SpeakerLevel level{};
    int16_t buf[960]{};
    level.apply(buf);
    assert(level.frame==0);
    for (unsigned j=0;j<3;++j) {
        for (unsigned i=0;i<480;++i) {
            buf[i*2]=INT16_MIN;buf[i*2+1]=INT16_MAX;
        }
        level.apply(buf);
        for (unsigned i=0;i<480;++i) {
            assert(buf[2*i]>=-16384 && buf[2*i+1]<=16383);
            if (i) assert(buf[2*i]<=buf[2*i-2] && buf[2*i+1]>=buf[2*i-1]);
        }
        if (!j) assert(buf[0]>=-18 && buf[958]==-8192);
        else assert(buf[958]==-16384 && buf[959]==16383);
    }
    // Exhaust the signed sample range at full volume, both channels.
    for (int i=-32768;i<=32767;++i) {
        buf[0]=int16_t(i);buf[1]=int16_t(i);
        level.apply(buf);
        assert(buf[0]==i/2 && buf[1]==buf[0]);
    }
}
int main() {
    testLevel();
    testPa();
    assert(WsaPair::channel(0x02170212,2)==2);
    assert(WsaPair::channel(0x02170222,2)==2);
    assert(!WsaPair::channel(0x02170222,0x102));
    assert(!WsaPair::channel(0x02170220,2));
    Bus b{};
    WsaPair p{};
    assert(!p.identify(b) && b.reads==8 && p.dev[0]==2 && p.dev[1]==1);
    b={};p={};b.mmio.status=4;
    assert(p.identify(b)<0 && !b.reads);
    b={};p={};b.mmio.ids[0]=b.mmio.ids[1];
    assert(p.identify(b)<0 && !b.reads);
    b={};p={};b.mmio.ids[0]^=0x10000;
    assert(p.identify(b)<0 && !b.reads);
    b={};p={};b.pa=true;
    assert(p.identify(b)<0 && b.reads==1);
    puts("PASS R35 WSA pair, reversed order, absent, duplicate, mismatched and active devices");
}
