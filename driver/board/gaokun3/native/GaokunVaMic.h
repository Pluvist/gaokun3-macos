// SPDX-License-Identifier: BSD-2-Clause-Patent
// Same VA v2.1 macro as R35. Only the 0/1 DMIC pair uses these two LPI pages.
#pragma once
#include <stdint.h>

namespace gaokun::adsp_board {
template<class IO,class Pins>
struct VaMic {
    IO &io;
    Pins &lpi;
    static constexpr unsigned offsets[]={0x94,0x84,0x88,0x104,0x100,0x400,0x404,0x418,0x40c};
    uint32_t saved[9]{},pin[3]{},clk=0,mux=0,tx=0;
    bool active=false,usingPins=false;
    int begin(bool zeroMux,unsigned dmicIdx=1,unsigned clkDiv=2,unsigned gainDb=16) {
        if (active || dmicIdx>1 || (clkDiv!=2 && clkDiv!=1) || gainDb>16) return -1;
        for (unsigned i=0;i<9;++i) {
            saved[i]=io.read(offsets[i]);
            if (saved[i]==UINT32_MAX) return -2;
        }
        if ((saved[1]&1) || (saved[2]&1) || (saved[5]&32)) return -3;
        if (!zeroMux) {
            pin[0]=lpi.read(0);pin[1]=lpi.read(4096);pin[2]=lpi.read(4);
            if (pin[0]==UINT32_MAX || pin[1]==UINT32_MAX || pin[2]==UINT32_MAX ||
                (pin[0]&0x38) || (pin[1]&0x38)) return -4;
            usingPins=true;
#include "R35DmicPins.inc"
            if ((lpi.read(0)&0x3ff)!=0x2c4 || (lpi.read(4096)&0x3ff)!=0xc4) return -5;
        }
        auto &va=io;
        const unsigned dmicClkReg=0x84,decMode=0;
        active=true;
#include "R35VaTx.inc"
        clk=io.read(0x84);mux=io.read(0x100);tx=io.read(0x400);
        if ((tx&0x3f)!=0x24 || ((mux>>4)&15)!=(zeroMux?0:dmicIdx+1) ||
            (zeroMux ? clk&1 : (clk&15)!=((clkDiv<<1)|1))) return -6;
        return 0;
    }
    bool stop() {
        bool ok=true;
        if (active) {
            // Mute TX before disconnecting its source or removing clocks.
            io.upd32(0x400,16,16);io.upd32(0x400,32,0);
            io.upd32(0x84,1,0);
            for (unsigned i=9;i;) {
                --i;
                io.w32(offsets[i],saved[i]);
                if (io.read(offsets[i])!=saved[i]) ok=false;
            }
            active=false;
        }
        if (usingPins) {
            lpi.w32(4,pin[2]&2);
            lpi.upd32(0,0x3ff,pin[0]);
            lpi.upd32(4096,0x3ff,pin[1]);
            if (lpi.read(0)!=pin[0] || lpi.read(4096)!=pin[1] || ((lpi.read(4)^pin[2])&2)) ok=false;
            usingPins=false;
        }
        return ok;
    }
};
} // namespace gaokun::adsp_board
