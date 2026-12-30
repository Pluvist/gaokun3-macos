// SPDX-License-Identifier: BSD-2-Clause-Patent
// R35 initWcd938x, scoped to the TX bus and MICB1. No HPH, MBHC, ADC,
// master/slave audio ports, or bias on an unrelated microphone.
MicBias bias{};
template<class Action> static int withBias(MacroIo::Reg &va,Action action) {
    bias={};bias.at=1;
    Swr bus{};
    auto &m=bus.mmio;
    SpeakerWindow lpi,slew,reset,tx,cc;
    if (!lpi.open(0x033c0000,0x3000) || !slew.open(0x0355a000,4096) ||
        !reset.open(0x0f16a000,4096) || !tx.open(0x03220000,4096) ||
        !cc.open(0x033ec000,4096) || !m.open(0x03330000,8192)) return -ENOMEM;
    bias.at=2;
    const uint32_t cfg=reset.read(0),value=reset.read(4),control=cc.read(16),rate=slew.read(0);
    if (cfg==UINT32_MAX || value==UINT32_MAX || control==UINT32_MAX ||
        rate==UINT32_MAX || (cfg&0x3c)) {
        bias.lo=cfg;bias.hi=value;bias.params=control;bias.version=rate;
        return -EBUSY;
    }
    uint32_t pins[3]{};
    for (unsigned i=0;i<3;++i) {
        pins[i]=lpi.read(i*4096);
        if (pins[i]==UINT32_MAX || (pins[i]&0x38)) {
            bias.at=10+i;bias.lo=pins[i];return -EBUSY;
        }
    }
    // Check ownership before taking the volatile SWR2/codec reset pair.
    const unsigned reg[]={0x90,0,4,8,0xd0,0xd4,0xd8,8};
    uint32_t saved[8]{};
    for(unsigned i=0;i<8;++i) {
        saved[i]=i<4?tx.read(reg[i]):va.read(reg[i]);
        // Bit 1 is reset, not a clock lease (lpass-{tx,va}-macro.c).
        if (saved[i]==UINT32_MAX || (reg[i]<=8 && (saved[i]&1))) {
            bias.at=20+i;bias.lo=saved[i];bias.hi=reg[i];return -EBUSY;
        }
    }
    auto pulse=[&]() {
        cc.upd32(16,2,2);IODelay(100);cc.upd32(16,2,0);IOSleep(5);
        return !(cc.read(16)&2);
    };
    reset.w32(4,0);reset.upd32(0,0x3ff,0x200);
    for (unsigned i=0;i<3;++i) lpi.upd32(4096*i,0x3ff,i?6:4);
    slew.upd32(0,0x3f,0x15);
    IOSleep(10);reset.w32(4,2);IOSleep(15);
    tx.upd32(0x90,1,1);
    tx.upd32(0,1,1);tx.upd32(4,1,1);
    tx.upd32(8,2,2);tx.upd32(8,1,1);tx.upd32(8,2,0);
    for (unsigned off=0xd0;off<=0xd8;off+=4) va.upd32(off,0xee,0xcc);
    va.upd32(8,2,2);va.upd32(8,1,1);va.upd32(8,2,0);
    bool master=false;
    auto run=[&]() -> int {
        bias.at=3;
        bias.lo=tx.read(8);bias.hi=va.read(8);bias.params=control;
        if ((bias.lo&3)!=1 || (bias.hi&3)!=1 || !pulse()) return -EIO;
        bias.lo=bias.hi=0;
        bias.version=m.read(kSwrCompHwVer);
        bias.params=m.read(kSwrCompParams);
        bus.wrFifoDepth=(bias.params>>10)&31u;
        if (bias.version!=0x1060000 || bias.params==UINT32_MAX || !bus.wrFifoDepth ||
            m.read(kSwrCompCfg)&1) return -ENXIO;
        bias.at=4;
        master=true;
        // SWR2 is power gated between clients. Linux swrm_runtime_resume
        // reinitializes the controller for a device without clock-stop.
        bool ready=false;
        for (unsigned n=0;n<2 && !ready;++n) {
            bias.at=4;
            bias.dev=0;bias.attempt=n+1;
            if (n) {
                reset.w32(4,0);IOSleep(5);
                m.w32(kSwrCompCfg,0);
                if (!pulse()) return -EIO;
            }
            m.w32(0x008,1); // SWRM_COMP_SW_RESET
            IODelay(105);
            m.w32(kSwrIntCpuEn,0);
#include "GaokunSwrStart.inc"
            m.w32(kSwrCompCfg,2);
            m.w32(kSwrIntClear,0xffffffffu);
            m.w32(kSwrCompCfg,3);
            if (n) {reset.w32(4,2);IOSleep(15);}
            const int id=bias.identify(bus);
            if (id && id!=-4) return -ENXIO;
            if (id) continue;
            bias.at=5;
            ready=bias.responsive(bus);
            if (!ready) {
                bias.fifo=m.read(kSwrCmdFifoStatus);bias.irq=m.read(0x200);
                bias.slave=m.read(kSwrMcpSlvStatus);
                m.w32(kSwrCmdFifoCmd,1);
            }
        }
        if (!ready) return -ENXIO;
        if (!requested(micWant)) return 0;
        if (bias.enable(bus)) return -EIO;
        bias.at=6;
        return action();
    };
    const int rc=run();
    bool ok=bias.disable(bus);
    reset.w32(4,0);IOSleep(2);
    if (master) {
        m.w32(kSwrIntCpuEn,0);m.w32(kSwrEnumCfg,0);m.w32(kSwrCompCfg,0);
        if (!pulse() || (m.read(kSwrCompCfg)&1)) ok=false;
    }
    cc.upd32(16,2,control);
    if ((cc.read(16)^control)&2) ok=false;
    for (unsigned i=8;i;) {
        --i;
        if (i<4) tx.w32(reg[i],saved[i]);else va.w32(reg[i],saved[i]);
        if ((i<4?tx.read(reg[i]):va.read(reg[i]))!=saved[i]) ok=false;
    }
    for (unsigned i=0;i<3;++i) {
        lpi.upd32(i*4096,0x3ff,pins[i]);
        if (lpi.read(i*4096)!=pins[i]) ok=false;
    }
    slew.upd32(0,0x3f,rate);
    reset.upd32(0,0x3ff,cfg);reset.w32(4,value&2);
    if (slew.read(0)!=rate || reset.read(0)!=cfg || ((reset.read(4)^value)&2)) ok=false;
    if (!ok) {micFault=true;return -EIO;}
    return rc;
}
