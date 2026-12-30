// SPDX-License-Identifier: BSD-2-Clause-Patent
// Model the exact SC8280XP SMMU register geometry and APM map/unmap
// responses. The kit performs real 4K table construction and inspection.
#include "GaokunAdspDma.h"
#include "GaokunAdspGraph.h"
#include "host_dma_tables.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <initializer_list>

using namespace gaokun::adsp_board;
using namespace gaokun::video;
using D=AudioDma;
namespace {
constexpr uint32_t slot=180,smr=0x800+4*slot,s2cr=0xc00+4*slot;
constexpr uint64_t pool=0x230000000ULL,data=pool+0x40000;
auto &tables = hostDmaTables<D::pool>();
uint32_t regs[kAperture/4];
uint32_t &reg(size_t at) {
    assert(!(at&3) && (at<kAppsSmmuGrSize || (at>=D::context && at<D::context+kPage)));
    return regs[at/4];
}
enum Test {Good,NoMap,NoSend,DropMap,DropUnmap,RejectUnmap,FailContext,AfterMapFault,Remap};
struct Trial {
    unsigned writes=0,commands=0;
    uint32_t token=0x118;
    Test mode=Good;
    GraphReply reply{};
    AudioMapResult report{};
    StreamSurvey survey{D::sid,D::bank};
    ArmSmmu4KIo io{this,kAperture,r32,r64,w32,w64,[](void *){return 0;}};
    AudioDma domain{io,report,tables,pool,data};
    explicit Trial(Test mode=Good):mode(mode) {
        memset(tables,0,sizeof(tables));
        memset(regs,0,sizeof(regs));
        reg(0)=0x230406;
        reg(0x20)=0x7c017ed4;reg(0x24)=0x6000007f;reg(0x28)=0x5111;
        reg(D::context)=0x9ace116;reg(D::attr)=kFault;
        reg(0x800+4*7)=0x84002a02;reg(0xc00+4*7)=0x3000078; // UEFI VPU firmware
        survey.complete=true;
        survey.attr=kFault;
    }
    static int r32(void *,size_t off,uint32_t *value) {*value=reg(off);return 0;}
    static int r64(void *,size_t off,uint64_t *value) {
        *value=reg(off)|(uint64_t(reg(off+4))<<32);return 0;
    }
    static int w32(void *p,size_t off,uint32_t value) {
        auto &t=*static_cast<Trial *>(p);
        ++t.writes;
        if (off<kAppsSmmuGrSize && off!=D::attr && off!=D::attr+0x800)
            assert(D::allows(slot,t.domain.saved,off,value));
        if (off==D::context+0x58) reg(off)&=~value;
        else reg(off)=value;
        return t.mode==FailContext && off==D::context+0x30;
    }
    static int w64(void *p,size_t off,uint64_t value) {
        assert(off==D::context+0x20 || off==D::context+0x28);
        return w32(p,off,uint32_t(value)) || w32(p,off+4,uint32_t(value>>32));
    }
    void verify() {
        assert(reg(smr)==(0x80000000|D::sid) && reg(s2cr)==D::bank);
        assert((reg(D::context)&1) && report.leaves==(domain.access==AudioAccess::Duplex?16u:8u));
        auto *l2=tables+512,*l3=l2+512;
        for (unsigned i=0;i<512;++i) {
            assert(tables[i]==(i==0 ? pool+4096+3 : 0));
            assert(l2[i]==(i==D::iova/(2<<20) ? pool+8192+3 : 0));
            const bool duplex=domain.access==AudioAccess::Duplex;
            unsigned index=i-(domain.access==AudioAccess::Capture?8:0);
            const uint64_t pte=(data+index*4096ULL)|(3ULL<<53)|(i>=8?0xe43:0xec3);
            assert(l3[i]==(index<(duplex?16u:8u) ? pte : 0));
        }
    }
    int xfer(const uint8_t *packet,unsigned n,GraphReply &response,uint32_t &status,bool &sent) {
        verify();
        GprPacket p{};
        assert(gpr_decode(packet,n,&p)==GprOk && p.size==n && p.src_port==kGraphPort && p.dst_port==AR_APM_IID);
        const bool unmap=commands++!=0;
        assert(p.opcode==(unmap ? AR_OP_MEM_UNMAP : AR_OP_MEM_MAP));
        uint32_t fields[5]{};
        assert(p.payload_bytes>=sizeof(fields));
        memcpy(fields,p.payload,sizeof(fields));
        if (!unmap) {
            assert(fields[0]==0x10003 && fields[1]==0 && fields[2]==D::iova+(domain.access==AudioAccess::Capture?D::bytes:0) &&
                   fields[3]==1 && fields[4]==(domain.access==AudioAccess::Duplex?65536u:32768u));
        } else assert(fields[0]==0x371);
        if (mode==NoSend) return -1;
        sent=true;
        if (mode==DropMap || (unmap && mode==DropUnmap)) return -2;
        uint8_t bytes[64]{};
        GprPacket rsp{};
        rsp.src_domain=GPR_DOMAIN_ADSP;rsp.dst_domain=GPR_DOMAIN_APPS;
        rsp.src_port=AR_APM_IID;rsp.dst_port=kGraphPort;rsp.token=p.token;
        rsp.opcode=GPR_OP_BASIC_RESULT;
        uint32_t result[]={p.opcode,uint32_t((mode==NoMap || (mode==RejectUnmap && unmap)) ? 7 : 0)};
        auto answer=[&](unsigned length) {
            const auto size=gpr_encode(bytes,sizeof(bytes),&rsp,result,length);
            return response.consume(bytes,size);
        };
        if (!unmap && mode!=NoMap) {
            assert(!answer(8)); // basic success has no handle
            rsp.opcode=AR_OP_MEM_MAP_DONE;
            result[0]=0;
            assert(!answer(4));
            result[0]=0x371;
            --rsp.token;assert(!answer(4));++rsp.token;
            assert(answer(4));
        } else assert(answer(8));
        status=response.status;
        if (unmap && mode==AfterMapFault) reg(D::context+0x58)=2;
        if (unmap && mode==Remap) reg(s2cr)=88;
        return status ? -3 : 0;
    }
    int run() {
        return domain.probe(survey,0x230406,slot,0,[&](AudioMapResult &r) {
            auto rpc=[&](auto &&...args){return xfer(args...);};
            if (domain.access==AudioAccess::Duplex) return mapAndRelease<DuplexDma>(r,token,reply,rpc);
            return domain.access==AudioAccess::Capture ?
                mapAndRelease<CaptureDma>(r,token,reply,rpc) : mapAndRelease<D>(r,token,reply,rpc);
        });
    }
};
}
int main() {
    assert(!D::allows(kSmmuGroups,0,smr,D::sid) && !D::allows(slot,0,0x800,0));
    assert(!D::allows(slot,0,smr,0x84000c01) && !D::allows(slot,0,s2cr,101));
    for (auto access:{AudioAccess::Playback,AudioAccess::Capture,AudioAccess::Duplex})
    for (auto type:{Good,NoMap,NoSend,DropMap,DropUnmap,RejectUnmap,FailContext,AfterMapFault,Remap}) {
        Trial t(type);
        t.domain.access=access;
        const int rc=t.run();
        assert((type==Good)==!rc);
        assert(reg(0x800+4*7)==0x84002a02 && reg(0xc00+4*7)==0x3000078);
        if (type==Good || type==NoMap || type==NoSend) {
            assert(!t.report.retained && t.report.restored && !reg(smr) && !reg(s2cr) &&
                   reg(D::attr)==kFault && !reg(D::attr+0x800) && !(reg(D::context)&1));
        } else assert(t.report.retained && !t.report.restored);
        if (type==Good) assert(t.report.ack==3 && t.commands==2 && t.report.phase==6);
        if (type==Remap) assert(reg(s2cr)==88);
    }
    for (unsigned i=0;i<10;++i) {
        Trial t;
        switch(i) {
        case 0: t.survey.matches=1;break;
        case 1: t.survey.users=1;break;
        case 2: t.survey.nested=1;break;
        case 3: reg(D::context)|=1;break;
        case 4: reg(0x48)=2;break;
        case 5: reg(0x1000+28)=0x30000|(D::bank<<8);break;
        case 6: reg(smr)=0x80000c01;break;
        case 7: t.domain.dataPa=pool;break;
        case 8: t.domain.tablePa=1ULL<<36;break;
        case 9: reg(s2cr)=kFault;break;
        }
        assert(t.run() && !t.writes && !t.commands);
    }
    puts("PASS isolated Q6APM 32 KiB RO playback + separate RW capture, NX, GPR map/unmap, fault and lost-ack retention");
}
