// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>

namespace gaokun::adsp_board {
#include "GaokunSwr.inc"

struct WsaPair {
    uint32_t status=0,frame=0,lo[2]{},hi[2]{};
    uint8_t dev[2]{},variant[2]{},revision[2]{},pa[2]{},fault[2]{};
    unsigned gpio[2]{},lpi[2]{},gout[2]{},lout[2]{},cc=0;
    unsigned found=0,at=0,reg=0;
    bool restored=false;
    // Linux qcom_swrm_enumerate reads six bytes in bus order. The
    // unique ID is DevId_0[3:0]. sdw_compare_devid compares 0217:0202,
    // class and unique ID. DevId_0[7:4] is the revision (2 here).
    static unsigned channel(uint32_t low, uint32_t high) {
        if ((low & 0xffffff00u)!=0x02170200u || (high&0xffff)!=2u) return 0;
        const auto id=low&15u;
        return id==1 || id==2 ? id : 0;
    }
    template<class Master>
    int identify(Master &s) {
        auto &m=s.mmio;
        at=3;
        for (unsigned ms=0;ms<600;ms+=10) {
            const auto ctl=m.r32(kSwrCompStatus);
            status=m.r32(kSwrMcpSlvStatus);
            if (ctl==UINT32_MAX || status==UINT32_MAX) return -62;
            frame=ctl&1u;
            unsigned ready=0;
            for(unsigned n=1;n<=11;++n)
                if (((status>>(n*2))&3u)==1) ++ready;
            if (frame && ready>=2) break;
            m.delay(10000);
        }
        at=4;
        for(unsigned n=1;n<=11;++n) {
            const auto state=(status>>(n*2))&3u;
            if (!state) continue;
            if (found>=2 || state!=1) return -63;
            const unsigned j=found++;
            lo[j]=m.r32(kSwrSlvDevId1Base+8*n);
            hi[j]=m.r32(kSwrSlvDevId2Base+8*n);
            const auto id=channel(lo[j],hi[j]);
            if (!id || dev[id-1]) return -64;
            dev[id-1]=uint8_t(n);
        }
        if (!frame || found!=2 || !dev[0] || !dev[1]) return -65;
        for (unsigned i=0;i<2;++i) {
            at=5+i;
            auto read=[&](uint16_t offset,uint8_t &dst) {
                reg=offset;
                return s.readReg(dev[i],offset,&dst)==0;
            };
            if (!read(0x3410,pa[i]) || pa[i]&1 || !read(0x3401,revision[i]) ||
                !read(0x3580,variant[i]) || !read(0x3413,fault[i])) return -66;
        }
        at=7;
        return 0;
    }
    unsigned bank=0,checked=0,expected=0,observed=0;
    // R35 register defaults match Linux wsa883x_reg_init. Re-read the
    // protection registers on both chips before routing any samples.
    template<class Master>
    int configure(Master &s) {
        if (at!=7 || !dev[0] || !dev[1] || dev[0]==dev[1]) return -67;
        auto &m=s.mmio;
        bank=(m.r32(kSwrMcpStatus)&1)^1;
        for(unsigned i=0;i<2;++i) {
            at=8+i;
            const auto target=dev[i];
            auto write=[&](uint16_t r,uint8_t v) {
                reg=r;return s.writeReg(target,r,v)==0;
            };
            auto update=[&](uint16_t r,uint8_t mask,uint8_t v) {
                reg=r;return s.updateReg(target,r,mask,v)==0;
            };
            auto check=[&](uint16_t r,uint8_t mask,uint8_t want) {
                reg=r;expected=want;
                uint8_t v=0;
                if(s.readReg(target,r,&v)) return false;
                observed=v;
                return (v&mask)==want;
            };
            if (!check(0x3410,1,0)) return -68;
            for (const auto &cfg:kWsa883xInit)
                if (!write(cfg.reg,cfg.val)) return -69;
            if (((variant[i]&15)==0 || (variant[i]&15)==2) && !update(0x346c,7,3)) return -70;
            if (!update(0x3408,2,0) || !update(0x3039,8,0) ||
                !update(0x346c,0xf0,0x90) || !update(0x3426,15,7) ||
                !write(0x346d,0x20) || !update(0x344b,1,1)) return -76;
            // PA Volume is inverted. Code 16 corresponds to control 15 (-3 dB).
            if (!check(0x3410,1,0) || !check(0x3416,255,0) ||
                !check(0x3044,255,0xc4) || !check(0x303d,255,0xe2) ||
                !check(0x347c,255,1) || !check(0x3478,255,0x1b) ||
                !check(0x305d,255,0x14) || !check(0x305e,255,0x1b) ||
                !check(0x344b,1,1) || !check(0x346d,0x3f,0x20)) return -77;
            checked|=1u<<i;
            // R35's DAC, COMP and BOOST data ports on the inactive bank.
            for (const auto &d:kSwrPorts) {
                const uint16_t base=uint16_t(unsigned(d.slvPort)<<8);
                const uint8_t offset=i ? d.off1R : d.off1L;
                const auto mp=i ? d.mPortR : d.mPortL;
                const uint16_t dp=base|(bank ? 0x30 : 0x20);
                if (!write(base|2,0) || !write(dp|2,d.si) ||
                    !write(dp|4,offset) || !write(dp,d.chMask)) return -78;
                m.w32(swrDpBlockCtrl1(mp),0);
                m.w32(swrDpPortHctrlBank(mp,bank),0xf0);
                if (d.bpMode!=0xff) m.w32(swrDpBlockCtrl3Bank(mp,bank),d.bpMode);
                m.w32(swrDpPortCtrlBank(mp,bank),uint32_t(d.chMask)<<24 |
                      uint32_t(d.off2)<<16 | uint32_t(offset)<<8 | d.si);
            }
        }
        at=10;
        m.w32(kSwrMcpFrameCtrlB0+0x40*bank,15);
        if (!s.waitWrDone() || s.writeReg(15,bank?0x70:0x60,15) ||
            (m.r32(kSwrMcpStatus)&1)!=bank) return -79;
        at=11;
        return 0;
    }
};
} // namespace gaokun::adsp_board
