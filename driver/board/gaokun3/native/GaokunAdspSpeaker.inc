// SPDX-License-Identifier: BSD-2-Clause-Patent
// R35 GaokunAudio::audioWorker, scoped to the two speaker GPIOs and SWR0.
// No input, HP, WCD or SWR1/2 access. The codec stays in reset on failure.
struct SpeakerWindow : gkusb::Window {
    uint32_t r32(unsigned off) const {return read(off);}
    void w32(unsigned off,uint32_t v) const {
        if (!ptr || off>=length || off%4) return;
        ptr[off/4]=v;
        __asm__ volatile("dsb sy":::"memory");
    }
    void upd32(unsigned off,uint32_t mask,uint32_t v) const {
        w32(off,(read(off)&~mask)|(v&mask));
    }
    static void delay(unsigned us) {
        if (us>=1000) IOSleep(us/1000);
        else IODelay(us);
    }
};
WsaPair spk{};
struct SpeakerPins {
    SpeakerWindow gpio,lpi,slew,cc;
    uint32_t cfg[2]{},lcfg[2]{},slewSaved=0,ccSaved=0;
    bool active=false;
    bool begin() {
        // Offsets 178/179 of TLMM and 10/11 of LPASS LPI. Only map these pages.
        spk.at=21;
        if (!gpio.open(0x0f1b2000,0x2000)) return false;
        spk.at=22;
        if (!lpi.open(0x033ca000,0x2000)) return false;
        spk.at=23;
        if (!slew.open(0x0355a000,0x1000)) return false;
        spk.at=24;
        if (!cc.open(0x032a9000,0x1000)) return false;
        ccSaved=cc.read(0xb0);
        slewSaved=slew.read(0);
        spk.at=25;
        spk.cc=ccSaved;
        if (ccSaved==UINT32_MAX || slewSaved==UINT32_MAX) return false;
        for (unsigned i=0;i<2;++i) {
            cfg[i]=gpio.read(i*4096);
            lcfg[i]=lpi.read(i*4096);
            spk.gpio[i]=cfg[i];
            spk.lpi[i]=lcfg[i];
            spk.at=26+i;
            // GPIO178/179 are the board's two dedicated SD_N lines.
            if (cfg[i]==UINT32_MAX || lcfg[i]==UINT32_MAX || (cfg[i]&0x3c)) return false;
        }
        active=true;
        for (unsigned i=0;i<2;++i) {
            gpio.w32(i*4096+4,0);
            gpio.upd32(i*4096,0x3ff,0x200); // R35 reset output, minimum drive
            lpi.upd32(i*4096,0x3ff,8|(i*2));
        }
        slew.upd32(0,0xf0000,0x50000);
        IOSleep(10);
        for (unsigned i=0;i<2;++i) {
            spk.at=28+i;
            spk.gout[i]=gpio.read(i*4096);
            spk.lout[i]=lpi.read(i*4096);
            if ((spk.gout[i]&0x23c)!=0x200 || (gpio.read(i*4096+4)&2) ||
                (spk.lout[i]&0x3f)!=(8|(i*2))) return false;
        }
        if ((ccSaved&2) && !pulse()) {spk.at=30;return false;}
        return true;
    }
    void reset(bool low) {
        for (unsigned i=0; i<2; ++i) gpio.w32(i*4096+4,low?0:2);
        IOSleep(low?2:15);
    }
    bool pulse() {
        cc.upd32(0xb0,2,2);
        IODelay(100);
        cc.upd32(0xb0,2,0);
        IOSleep(5);
        return !(cc.read(0xb0)&2);
    }
    bool end() {
        if (!active) return true;
        reset(true);
        cc.upd32(0xb0,2,ccSaved);
        bool ok=!((cc.read(0xb0)^ccSaved)&2);
        for (unsigned i=0;i<2;++i) {
            const unsigned off=i*4096;
            lpi.upd32(off,0x3ff,lcfg[i]);
            // Keep SD_N driven low after stopping, even if firmware left it high.
            gpio.upd32(off,0x3ff,(cfg[i]&0x1c3)|0x200);
            if (lpi.read(off)!=lcfg[i] || (gpio.read(off+4)&2) || !(gpio.read(off)&0x200))
                ok=false;
        }
        slew.upd32(0,0xf0000,slewSaved);
        active=false;
        return ok && slew.read(0)==slewSaved;
    }
};

using Swr=SwrMaster<SpeakerWindow>;
SpeakerPins *activePins=nullptr;
bool speakerFault=false;

template<class Action>
static int withSpeakers(Action action) {
    if (speakerFault || !macroReady || vaId!=0x201 || vaMclk || wsaMclk || wsaSwr ||
        wsaRead.generation!=0x1060000 || wsaRead.parameters!=0x1684066 ||
        !wsaRead.restored) return -EBUSY;
    spk={};spk.at=1;
    MacroIo io{};
    SpeakerPins pins{};
    Swr swr{};
    if (!io.va.open(0x03370000,4096) || !io.wsa.open(0x03240000,4096) ||
        !io.swr.open(0x03250000,8192,true) || !swr.mmio.open(0x03250000,8192)) return -ENOMEM;
    wsaRead={};
    const int rc=wsaRead.withClocks(io,[&]() -> int {
        auto &m=swr.mmio;
        if (!pins.begin()) return -71;
        pins.reset(false);
        spk.at=2;
        if (wsaRead.generation!=0x1060000 || wsaRead.parameters!=0x1684066 ||
            m.read(kSwrCompCfg)&1 || io.read(1,8)!=1) return -72;
        // WSA v2.1, Linux lpasscc-sc8280xp SWR_WSA_CGCR. No shared clock reset.
        io.write(1,8,3);IODelay(20);io.write(1,8,1);
        if (io.read(1,8)!=1 || !pins.pulse()) return -73;
        swr.wrFifoDepth=(wsaRead.parameters>>10)&31;
        if (!swr.wrFifoDepth) return -74;
        m.w32(kSwrIntCpuEn,0);
#include "GaokunSwrStart.inc"
        int result=spk.identify(swr);
        activePins=&pins;
        if (!result) result=action(swr,io);
        activePins=nullptr;
        pins.reset(true);
        m.w32(kSwrIntCpuEn,0);
        m.w32(kSwrEnumCfg,0);
        m.w32(kSwrCompCfg,0);
        if (!pins.pulse() || (m.read(kSwrCompCfg)&1)) {
            speakerFault=true;
            return -75;
        }
        return result;
    });
    spk.restored=pins.end() && wsaRead.restored && !speakerFault;
    if (!spk.restored) speakerFault=true;
    return rc;
}
