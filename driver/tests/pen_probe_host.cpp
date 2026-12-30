// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "../tools/pen/PressureProbe.h"
#include <cassert>
#include <cstdio>

int main() {
    // Synthetic input collection; actual size is selected at enumeration.
    uint8_t desc[] = {6,10,255,9,0x21,0xa1,1,0x85,0x55,
        0x15,0,0x26,0xff,0,0x75,8,0x95,10,9,0x22,0x81,2,0xc0};
    gkprobe::PressureProbe p;
    uint8_t b[65] = {0x55,0x55,9,0,1,2,3,4,5,0,0};
    p.receive(0x55,b,11);
    assert(p.rejected==1 && !p.reports);
    for (unsigned i=0; i<sizeof(desc); ++i) assert(!p.configure(desc,i));
    assert(!p.configure(nullptr,sizeof(desc)));
    for (unsigned n=10; n<=63; ++n) {
        desc[17] = uint8_t(n);
        assert(p.configure(desc,sizeof(desc)));
        for (unsigned i=0; i<=sizeof(b); ++i) {
            const unsigned before=p.reports;
            p.receive(0x55,b,i);
            assert(p.reports==before+unsigned(i==n+1));
        }
        assert(p.zero==1 && p.rejected==65);
        p.receive(0x55,nullptr,n);
        assert(p.rejected==66);
        for (unsigned i=0; i<=255; ++i) {
            if(i==0x55)continue;
            p.receive(i,b,n+1);
            b[0]=uint8_t(i);
            p.receive(0x55,b,n+1);
        }
        assert(p.reports==1 && p.rejected==576);
        p.receive(0x55,b+1,n);           // stripped ID, freq1 looks like an ID
        assert(p.reports==1 && p.rejected==577);
        b[0]=0x55;
        assert(p.configure(desc,sizeof(desc)));
        p.receive(0x55,b,n+1);            // trailing zero, older slots nonzero
        b[9]=0xfe; b[10]=0x3f;
        p.receive(0x55,b,n+1);
        p.receive(0x55,b,n+1);
        assert(p.peak==16382 && p.nonzero==2 && p.changes==1);
        b[9]=0xff; b[10]=0xff; p.receive(0x55,b,n+1);
        b[9]=b[10]=0; p.receive(0x55,b,n+1);
        p.receive(0x55,b,n+1);
        assert(p.zero==3 && p.changes==3 && p.releases==1 && p.peak==65535);
        b[9]=1; p.receive(0x55,b,n+1);
        p.reject();
        b[9]=0; p.receive(0x55,b,n+1);
        assert(p.releases==1 && p.changes==4 && p.rejected==1);
    }
    desc[17]=64;
    assert(!p.configure(desc,sizeof(desc)) && !p.reports);
    desc[17]=10;
    uint8_t extra[sizeof(desc)+4]={};
    std::memcpy(extra,desc,sizeof(desc)-1);
    extra[sizeof(desc)-1]=9; extra[sizeof(desc)]=0x23;
    extra[sizeof(desc)+1]=0x91; extra[sizeof(desc)+2]=2;
    extra[sizeof(desc)+3]=0xc0;
    assert(!p.configure(extra,sizeof(extra)));
    assert(p.configure(desc,sizeof(desc)));
    for (unsigned raw=0; raw<=65535; ++raw) {
        b[9]=uint8_t(raw); b[10]=uint8_t(raw>>8);
        p.receive(0x55,b,11);
        assert(p.peak==raw && p.changes==raw && p.reports==raw+1);
    }
    assert(p.zero==1 && p.nonzero==65535 && !p.rejected && !p.releases);
    std::puts("PASS IF0 aggregation: 54 descriptor lengths, 65536 raw values, isolation, duplicates and gaps");
}
