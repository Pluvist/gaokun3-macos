// SPDX-License-Identifier: BSD-2-Clause-Patent
// Exercise the real storage handoff without a board, firmware or disk image.
#define GK3_SHARED_APFS 1
#include "GaokunNvmeGpt.h"
#include "GaokunUsbExfat.h"
#include "GaokunWifiSmmu.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {
using namespace GaokunUsbStoreCore;
namespace P = GaokunNvme::Pcie;
namespace W = GaokunWifi::Smmu;
namespace N = GaokunNvme;

struct Queue {
    VirtualGpt g{};
    uint32_t pages[3072]{}, super[1024]{};
    uint64_t corrupt = UINT64_MAX;
    const char *read(uint64_t lba, unsigned count=1) {
        auto *dest = reinterpret_cast<uint8_t *>(pages+2048);
        if (lba == kVgptDataLba && count==8) memcpy(dest, super, sizeof(super));
        else if (count!=1 || !readVirtualGptSector(g,lba,dest)) return "read";
        if (lba==corrupt) dest[19]^=1;
        return nullptr;
    }
    void seal() {
        constexpr uint64_t mod=0xffffffffULL;
        uint64_t a=0, b=0;
        for (unsigned i=2; i<1024; ++i) { a+=super[i]; b+=a; }
        super[0]=mod-((a+b)%mod);
        super[1]=mod-((a+super[0])%mod);
    }
    void entries() {
        uint8_t array[16384]{};
        memcpy(array, g.entry0, 512);
        for (auto *h : {g.priHdr, g.bakHdr}) {
            writeLe32(h+88, crc32Ieee(array, sizeof(array)));
            writeLe32(h+16, 0);
            writeLe32(h+16, crc32Ieee(h, 92));
        }
    }
    N::Report r{};
    bool probe(const char *want, N::TrialLayout *layout=nullptr) {
        r={};
        r.sector=512;
        r.blocks=g.totalBlocks;
        r.rwRequested=true;
        const char *s=N::probeGptQueue(*this,r,pages,false,layout);
        return s && !strcmp(want,s);
    }
};

void gpt() {
    Queue q;
    assert(buildVirtualGpt(N::kSharedImageSectors,GkImages::storeGuid,2097152,&q.g));
    q.super[6]=1;
    memcpy(q.super+8,"NXSB",4);
    q.super[9]=4096;
    writeLe64(reinterpret_cast<uint8_t *>(q.super+10),N::kSharedImageSectors/8);
    memcpy(q.super+18,GkImages::storeId,16);
    q.seal();
    assert(q.probe("gpt-ok") && q.r.systemMask==7 && q.r.writeSlot==1 && q.r.writeEnable);
    assert(!q.r.espWritable && q.r.writeStart==kVgptDataLba && q.r.writeBlocks==N::kSharedImageSectors);
    q.super[18]^=1;
    q.seal();
    assert(q.probe("wrong-shared-store") && !q.r.writeEnable);
    q.super[18]^=1;
    assert(q.probe("wrong-shared-store") && !q.r.writeEnable);
    q.seal();
    // Transform the mock entries into an ESP and an exFAT container.
    auto *e=q.g.entry0;
    assert(buildVirtualGpt(N::kSharedImageSectors+4096,GkImages::storeGuid,2097152,&q.g));
    memcpy(e,e+128,16);
    writeLe64(e+128,0x11d2f81fc12a7328ULL);
    writeLe64(e+136,0x3bc93ec9a0004bbaULL);
    q.entries();
    N::TrialLayout l{};
    assert(q.probe("usb-layout-ok",&l) && !q.r.writeEnable && l.esp.blocks==2097152);
    assert(q.probe("no-shared-store") && !q.r.writeEnable);
    q.corrupt=q.g.totalBlocks-30;
    assert(q.probe("backup-array-crc",&l));
    q.corrupt=4;
    assert(q.probe("array-crc",&l));
    q.corrupt=UINT64_MAX;
    q.g.mbr[466]=7;
    assert(q.probe("usb-mbr",&l));
    q.g.mbr[466]=0;
    writeLe64(e+128+32,kVgptDataLba);
    q.entries();
    assert(q.probe("overlap",&l) && q.probe("overlap"));
}

void exfat() {
    // 126 512-byte clusters, a single FAT, bitmap, upcase and root.
    constexpr unsigned sectors=153, base=1024;
    std::vector<uint8_t> disk(sectors*512);
    auto *b=disk.data();
    memcpy(b+3,"EXFAT   ",8);
    writeLe16(b+510,0xaa55); writeLe16(b+104,0x100);
    writeLe64(b+64,base); writeLe64(b+72,sectors);
    writeLe32(b+80,24); writeLe32(b+84,1); writeLe32(b+88,25);
    writeLe32(b+92,126); writeLe32(b+96,4);
    b[108]=9; b[110]=1;
    uint32_t sum=0;
    for (unsigned i=0; i<11*512; ++i)
        if (i!=106 && i!=107 && i!=112) sum=((sum>>1)|(sum<<31))+b[i];
    for (unsigned i=11*512; i<12*512; i+=4) writeLe32(b+i,sum);
    for (unsigned i=2; i<=4; ++i) writeLe32(b+24*512+i*4,0xffffffff);
    auto *bitmap=b+25*512;
    bitmap[0]=bitmap[1]=0xff;
    auto *dir=b+27*512;
    dir[0]=0x81; writeLe32(dir+20,2); writeLe64(dir+24,16);
    dir[32]=0x82; writeLe32(dir+52,3); writeLe64(dir+56,128);
    auto *file=dir+64;
    file[0]=0x85; file[1]=2;
    file[32]=0xc0; file[33]=3; file[35]=10;
    writeLe64(file+40,4096); writeLe64(file+56,4096);
    file[64]=0xc1;
    for (unsigned i=0; i<10; ++i) writeLe16(file+66+2*i,"Shared.raw"[i]);
    auto read=[&](uint64_t lba,unsigned n,uint8_t *out) {
        assert(lba>=base && lba+n<=base+sectors && n<=8);
        memcpy(out,b+(lba-base)*512,n*512);
        return true;
    };
    uint8_t scratch[4096];
    PhysicalExtent ext[kMaxFileExtents];
    unsigned n=0;
    auto check=[&](unsigned first) {
        writeLe32(file+52,first);
        writeLe16(file+2,exfatEntrySetChecksum(file,3));
        return findSharedRaw(read,scratch,base,sectors,8,ext,&n);
    };
    assert(check(5) && n==1 && ext[0].physLba512==base+28 && ext[0].count512==8);
    assert(!check(2) && !check(3) && !check(4));
    bitmap[1]=0;
    assert(!check(5));
    bitmap[1]=0xff;
    b[106]=2;
    assert(!check(5));
    b[106]=0; b[1024]=1;
    assert(!check(5));
}

struct Bus {
    uint32_t reg[0x10100/4]{};
    bool stopped=true;
    Bus() { reg[0]=10|(1U<<27); reg[1]=19|(6U<<21)|(6U<<16); reg[5]=17; }
    uint32_t read(unsigned off) { return reg[off/4]; }
    uint64_t read64(unsigned off) { return read(off)|(uint64_t(read(off+4))<<32); }
    void write(unsigned off, uint32_t val) {
        reg[off/4]=val;
        if (off==P::kControl) reg[P::kAck/4]=val;
        if (off==P::kCmdProd) reg[P::kCmdCons/4]=val;
    }
    void write64(unsigned off,uint64_t val) { write(off,uint32_t(val)); write(off+4,val>>32); }
    bool exclusiveAndStopped() const {return stopped;}
    void spin() {}
    void clean(P::Tables &) {}
    void cleanRange(const void *,size_t) {}
};

void wifi() {
    const uint64_t pa[]={0x81000000,0x81004000,0x81008000,0x8100c000};
    const uint64_t wp[]={0x82000000,0x82004000,0x82008000};
    uint64_t buf[]={0x83000000};
    const W::Buffer wb[]={ {0x84000000,false,false} };
    P::Tables t{};
    P::Trace trace{};
    W::WifiTables wt{};
    W::State st{};
    Bus usb;
    assert(P::start(usb,t,pa,nullptr,0,trace));
    assert(P::start(usb,t,pa,buf,1,trace,true));
    assert(usb.read(P::kAck)==0);
    assert(W::checkOwner(usb,t,pa,true)); // cannot require a live queue before USB-only setup
    assert(!P::start(usb,t,pa,nullptr,0,trace,true));
    for (auto d:t.directory) assert(!d);
    assert(!t.streams[0][0] && !t.context[0] && !t.l3[0]);
    auto attach=[&]() {
        return W::attachWifi(usb,t,pa,nullptr,0,wt,wp,wb,1,nullptr,st,nullptr,nullptr,true);
    };
    for (auto off : {P::kAck, P::kEvtProd, P::kEvtCons}) {
        const auto prev=usb.read(off);
        usb.write(off, off==P::kAck ? 0 : 1);
        assert(attach() && !st.attached && !st.uncertain && !t.directory[W::kWifiL1]);
        usb.write(off, prev);
    }
    usb.stopped=false;
    assert(attach());
    usb.stopped=true;
    t.directory[W::kNvmeL1]=1;
    assert(attach());
    t.directory[W::kNvmeL1]=0;
    assert(!attach() && st.attached && !t.directory[W::kNvmeL1] && t.directory[W::kWifiL1]);
    assert(!W::detachWifi(usb,t,wt,st));
    assert(!t.directory[W::kWifiL1]);
    Bus internal;
    assert(!P::start(internal,t,pa,buf,1,trace));
    const uint64_t original[]={0x83000000};
    assert(t.directory[W::kNvmeL1] && !W::checkOwner(internal,t,pa));
    assert(!W::attachWifi(internal,t,pa,original,1,wt,wp,wb,1,nullptr,st));
    assert(!W::detachWifi(internal,t,wt,st) && W::matchesNvme(t,original,1));
}
}
int main() {
    gpt();
    exfat();
    wifi();
    puts("PASS USB physical/virtual GPT, NXSB, exFAT allocation and PCIe Wi-Fi isolation");
}
