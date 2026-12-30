/* SPDX-License-Identifier: GPL-2.0-only */
/* Run UniXNU/QcomIris's register model with the board IDs and two real
 * aliases. Link the exact IrisStreams.c used by the kernel. */
#include "IrisStreams.h"
#define main upstream_mmu_main
#include "mmu_host.c"
#undef main

enum {bank=101, base=0x80000+4096*bank, fault=0x20000};
static uint32_t reg(unsigned offset)
{
    uint32_t value;
    assert(!r32(NULL,offset,&value));
    return value;
}
static int write_register(void *cookie, size_t at, uint32_t value)
{
    if (at==base+0x58) value=reg((unsigned)at)&~value;
    return w32(cookie,at,value);
}
int main(void)
{
    ArmSmmu4KIo bus=io;
    bus.write32=write_register;
    w32(NULL,0x20,0x7c017ed4);
    w32(NULL,0x24,0x6000007f);
    w32(NULL,0x28,0x5111);
    w32(NULL,base,0x30292114);
    w32(NULL,base+0x10,0x24060);
    w32(NULL,0x1000+4*bank,fault);
    w32(NULL,0x800+4*171,0x84002a02);
    w32(NULL,0xc00+4*171,0x03000078);
    const ArmSmmu4KStream routes[2]={{9,0x2a00},{10,0x2e00}};
    for (unsigned j=0;j<2;++j) w32(NULL,0xc00+4*routes[j].slot,fault);
    ArmSmmu4KStreamResult report={0};
    ArmSmmu4KStreamState ownership={0};
    w32(NULL,0,0x210406);
    assert(!ArmSmmu4KCheckFaultedStreams(&bus,routes,2,bank,&report));
    w32(NULL,0,0x250406);
    assert(!ArmSmmu4KCheckFaultedStreams(&bus,routes,2,bank,&report));
    w32(NULL,0x800+4*31,0x84002a00);
    assert(ArmSmmu4KCheckFaultedStreams(&bus,routes,2,bank,&report)==ArmSmmu4KOverlap);
    w32(NULL,0x800+4*31,0);
    struct qcom_iris_mmu domain={0};
    assert(!qcom_iris_mmu_prepare(&domain,&memory,&pages,&visibility,36));
    assert(!qcom_iris_mmu_program(&domain,&bus,bank,bank,100000));
    uint32_t iova=0;
    const struct qcom_iris_segment segs[]={{0x108000000ull,0x400000}};
    assert(!qcom_iris_mmu_map(&domain,segs,1,1u<<20,&iova) && iova==0x25800000u);
    assert(reg(base+0x38)==0xff44 && reg(base+0x3c)==0);
    for (uint32_t off=0;off<0x400000;off+=4096) {
        uint64_t pte=walk(&domain,iova+off);
        assert((pte & 0x0000fffffffff000ull)==0x108000000ull+off);
        assert(((pte>>2)&7)==0 && ((pte>>8)&3)==2);
    }
    assert(!walk(&domain,iova-4096) && !walk(&domain,iova+0x400000));
    assert(!ArmSmmu4KAttachStreams(&bus,&ownership,routes,2,bank,&domain.context,&report));
    assert(!ArmSmmu4KObserveStreams(&bus,&ownership,&domain.context,&report));
    for (unsigned j=0;j<2;++j) {
        assert(reg(0x800+4*routes[j].slot)==(0x80000000u|routes[j].sid));
        assert(reg(0xc00+4*routes[j].slot)==bank);
    }
    assert(!ArmSmmu4KFaultStreams(&bus,&ownership,&report));
    assert(!qcom_iris_mmu_unmap(&domain,iova,0x400000));
    assert(!qcom_iris_mmu_disable(&domain));
    qcom_iris_mmu_free(&domain);
    assert(reg(0x800+4*171)==0x84002a02 && reg(0xc00+4*171)==0x03000078);
    puts("PASS SC8280XP video CB101 and two exact DMA routes, preserved firmware route");
}
