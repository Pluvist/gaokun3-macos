// SPDX-License-Identifier: BSD-2-Clause-Patent
// Synthetic 1 GiB ESP, sparse to keep the test small. Exercise the production
// parser including its FAT cache and its partial-cluster copy.
#include "GaokunWifiFw.h"
#include <cassert>
#include <cstdio>
#include <vector>
namespace fw=gaokun::wifi::fw;
static void put(uint8_t *at, uint32_t n) {
    for (unsigned i=0;i<4;++i) at[i]=uint8_t(n>>(i*8));
}
struct Volume {
    static constexpr unsigned cluster=4096, data=512*(32+2*2048);
    uint8_t bpb[cluster]{},fat[cluster]{},root[cluster]{},dir[cluster]{},marker[cluster]{};
    unsigned calls=0,allocs=0;
    bool failMarker=false;
    std::vector<uint8_t> output;
    fw::Workspace work{};
    Volume() {
        bpb[510]=0x55;bpb[511]=0xaa;
        put(bpb+11,0x20080200);bpb[16]=2;
        put(bpb+32,2097152);put(bpb+36,2048);put(bpb+44,2);
        bpb[66]=0x29;put(bpb+67,0x12345678);
        memcpy(bpb+71,"MAC27EFI   FAT32   ",19);
        memcpy(root,"WIFI_FW    ",11);root[11]=0x10;root[26]=3;
        memcpy(root+32,"GK3READYTXT",11);root[43]=0x20;root[58]=4;
        put(root+60,65);memset(marker,'a',64);marker[64]='\n';
        memcpy(dir,"BOARD-2 BIN",11);dir[11]=0x20;dir[26]=5;put(dir+28,5001);
        put(fat+16,0x0fffffff);put(fat+20,9);put(fat+36,0x0fffffff);
    }
    int read(bool installed=true, const char *name="board-2.bin", unsigned min=5001) {
        output.clear();calls=allocs=0;
        auto io=[this](uint64_t off,uint8_t *dst,uint32_t n) {
            ++calls;
            assert(n==cluster && off%cluster==0 && off+n<=1024ULL*1024*1024);
            switch(off) {
            case 0:memcpy(dst,bpb,n);break;
            case 16384:memcpy(dst,fat,n);break;
            case data:memcpy(dst,root,n);break;
            case data+cluster:memcpy(dst,dir,n);break;
            case data+2*cluster:if(failMarker)return false;memcpy(dst,marker,n);break;
            case data+3*cluster:memset(dst,0x31,n);break;
            case data+7*cluster:memset(dst,0x41,n);break;
            default:return false;
            }
            return true;
        };
        auto alloc=[this](uint32_t n) {
            ++allocs;output.resize(n);return output.data();
        };
        uint32_t size=~0U;
        int r=fw::readFile(work,io,alloc,"WIFI_FW",name,min,5001,size,true,installed);
        if (r==fw::Ok) {
            assert(size==5001 && allocs==1);
            for(unsigned i=0;i<size;++i)assert(output[i]==(i<cluster?0x31:0x41));
        } else assert(size==0);
        return r;
    }
};
int main() {
    Volume v;
    assert(v.read(false)==fw::ErrBpb && v.calls==1 && !v.allocs);
    assert(v.read()==fw::Ok);
    // mkfs.fat 4.2 -F 32 -s 8 -n MAC27EFI on 1 GiB with 63 sectors/track.
    put(v.bpb+32,2097144);assert(v.read()==fw::ErrBpb && !v.allocs);
    v.bpb[24]=63;assert(v.read()==fw::Ok);
    assert(v.read(false)==fw::ErrBpb && !v.allocs);
    for(unsigned sectors:{2097143u,2097145u,2097081u,2097153u}) {
        put(v.bpb+32,sectors);assert(v.read()==fw::ErrBpb && !v.allocs);
    }
    put(v.bpb+32,2097152);v.bpb[24]=0;
    assert(v.read(true,"other.bin")==fw::ErrBpb && !v.allocs);
    assert(v.read(true,"board-2.bin",32)==fw::ErrBpb && !v.allocs);
    for(unsigned off:{11u,13u,14u,16u,32u,36u,40u,44u,66u,71u,82u,510u}) {
        v.bpb[off]^=0x20;assert(v.read()==fw::ErrBpb && !v.allocs);v.bpb[off]^=0x20;
    }
    for(unsigned off:{32u,43u,58u,60u}) {
        v.root[off]^=0x10;assert(v.read()==fw::ErrBpb && !v.allocs);v.root[off]^=0x10;
    }
    v.marker[64]='x';assert(v.read()==fw::ErrBpb && !v.allocs);v.marker[64]='\n';
    v.marker[40]=0;assert(v.read()==fw::ErrBpb && !v.allocs);v.marker[40]='7';
    put(v.fat+16,4);assert(v.read()==fw::ErrBpb && !v.allocs);put(v.fat+16,0x0fffffff);
    v.failMarker=true;assert(v.read()==fw::ErrBpb && !v.allocs);
    // The original fixed-serial disk has no installer marker.
    put(v.bpb+67,fw::kMac27EfiSerial);v.root[32]=0;
    assert(v.read(false)==fw::Ok && v.read()==fw::Ok);
    puts("PASS fixed ESP and installed ESP, fragmented read, marker and geometry refusals");
}
