// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "GaokunAdspSwr.h"

namespace gaokun::adsp_board {
// Gaokun3 DTS: wcd9380-tx@0,3 on SWR2, DMIC0/1 supplied by MIC BIAS1.
struct MicBias {
    uint32_t at=0,version=0,params=0,lo=0,hi=0,dev=0,reg=0;
    uint8_t voltage=0,off=0;
    uint32_t fifo=0,irq=0,slave=0,attempt=0;
    uint8_t chip[2]{};
    int result=0;
    bool active=false;
    template<class Bus> int identify(Bus &io) {
        auto &m=io.mmio;
        for (unsigned ms=0;ms<500;ms+=10) {
            auto state=m.r32(kSwrMcpSlvStatus);
            if (state==UINT32_MAX) return -1;
            if (m.r32(kSwrCompStatus)&1) {
                for(unsigned i=1;i<=11;i++) {
                    const auto kind=(state>>(i*2))&3u;
                    if (!kind) continue;
                    if (kind!=1 || dev) return -2;
                    lo=m.r32(kSwrSlvDevId1Base+8*i);
                    hi=m.r32(kSwrSlvDevId2Base+8*i)&0xffff;
                    // qcom_swrm_enumerate assembles DevId0..5 in bus order.
                    const uint32_t vendor=((lo>>8)&255)<<8 | ((lo>>16)&255);
                    const uint32_t part=(lo>>24)<<8 | (hi&255);
                    if (vendor!=0x0217 || part!=0x010d || (hi>>8)!=0 || (lo&15)!=3) return -3;
                    dev=i;
                }
                if (dev) return 0;
            }
            m.delay(10000);
        }
        return -4;
    }
    // R35 reads the digital ID first. An enum slot alone can be stale on
    // wake. Require an actual transaction from the newly attached slave.
    template<class Bus> bool responsive(Bus &io) {
        if (!dev || active) return false;
        io.mmio.delay(12000);
        reg=0x3403;
        result=io.readReg(dev,reg,&chip[0]);
        if (result) return false;
        reg=0x3404;
        result=io.readReg(dev,reg,&chip[1]);
        if (result) return false;
        reg=0x3022;
        result=io.readReg(dev,reg,&voltage);
        return !result;
    }
    template<class Bus> int enable(Bus &io) {
        if (!dev || active || (voltage&0xc0)) return -2;
        active=true;
        auto set=[&](uint16_t addr,uint8_t mask,uint8_t value) {
            reg=addr;
            if (addr==0x3022 && mask==0xc0) {
                // Check the voltage selector independently before enabling the supply.
                if (io.readReg(dev,addr,&voltage) || voltage!=0x10) return false;
            }
            return !io.updateReg(dev,addr,mask,value) && io.waitWrDone();
        };
#include "R35MicBias.inc"
        io.mmio.delay(2000);
        return !io.readReg(dev,0x3022,&voltage) && voltage==0x50 ? 0 : -3;
    }
    template<class Bus> bool disable(Bus &io) {
        if (!active) return true;
        if (io.updateReg(dev,0x3022,0xc0,0) || !io.waitWrDone() ||
            io.readReg(dev,0x3022,&off) || (off&0xc0)) return false;
        active=false;
        return true;
    }
};
}
