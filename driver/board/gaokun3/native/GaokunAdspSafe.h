// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "GaokunAudioReach.h"
#include "GaokunAdspPcm.h"

namespace gaokun::adsp_board {
#include "R35Sine.inc"

// Gaokun R35's 750 Hz diagnostic, attenuated, with separate channels,
// 10 ms ramps and silent head/tail. The HAL never selects this source.
inline int16_t tone(unsigned period, unsigned frame, unsigned channel) {
    if (period<8+channel*40 || period>=38+channel*40) return 0;
    const auto i=(period-8-channel*40)*480+frame;
    const auto ramp=i<480 ? i : i>=29*480 ? 30*480-1-i : 480;
    return int16_t(int(kSine64[i%64])*int(ramp)/(12*480));
}

// Preserve headroom at maximum system volume. Ramp from zero on the
// first non-silent period of each power cycle. No extra PA or boost gain.
struct SpeakerLevel {
    // Linux SOC_SINGLE_S8_TLV: n represents n-84 dB. Use the upstream
    // conservative digital ceiling, leaving PA at control 15 (-3 dB).
    static constexpr uint8_t digital=81, pa=15;
    static constexpr uint8_t rxValue=uint8_t(int(digital)-84);
    static_assert(digital<=audio::Wsa883xSafetyGuard::kBringupMaxDigitalGain &&
                  pa<=audio::Wsa883xSafetyGuard::kBringupMaxPaGain);
    static constexpr unsigned limit=16384, attack=960; // -6 dBFS, 20 ms
    unsigned frame=0;
    void apply(int16_t *data) {
        for (unsigned i=0;i<PcmQueue::frames;++i,data+=2) {
            if (frame<attack && (frame || data[0] || data[1])) ++frame;
            for (unsigned ch=0;ch<2;++ch)
                data[ch]=int16_t((int32_t(data[ch])*int32_t(frame))/int32_t(attack*2));
        }
    }
};

struct PaGuard {
    audio::Wsa883xSafetyGuard guard[2]{};
    unsigned checks=0,enabled=0,muted=0,reg=0,bad=0;
    template<class Bus> bool check(Bus &s,uint8_t dev,uint16_t addr,uint8_t mask,uint8_t want) {
        uint8_t v=0;
        reg=addr;
        if (s.readReg(dev,addr,&v) || (v&mask)!=want) {bad=v;return false;}
        return true;
    }
    template<class Bus> bool enable(Bus &s,const uint8_t (&dev)[2],uint64_t (*us)(),const volatile uint32_t *pcm) {
        if (!pcm || enabled || checks) return false;
        for (unsigned n=0;n<PcmQueue::slots*PcmQueue::stride/4;++n) if (pcm[n]) return false;
        // Confirm the Linux WSA883x safety register values after setting
        // up the ports. Only R35's DAC+COMP+BOOST profile is supported.
        for (unsigned i=0;i<2;++i) {
            const auto d=dev[i];
            uint8_t dig=0,pa=0;
            if (!guard[i].validateGain(audio::WsaGainTier::BringupSafe,SpeakerLevel::digital,SpeakerLevel::pa,dig,pa) ||
                dig!=SpeakerLevel::digital || pa!=SpeakerLevel::pa || !check(s,d,0x3410,1,0) ||
                !check(s,d,0x3414,255,0) || !check(s,d,0x3416,255,0) ||
                !check(s,d,0x3044,255,0xc4) || !check(s,d,0x303d,255,0xe2) ||
                !check(s,d,0x3478,255,0x1b) || !check(s,d,0x347c,255,1) ||
                !check(s,d,0x305d,255,0x14) || !check(s,d,0x305e,255,0x1b) ||
                !check(s,d,0x344b,1,1) || !guard[i].markProtectionInitApplied(true))
                return false;
            guard[i].markPullRingPrepared(true,true);
            checks|=1u<<i;
        }
        for (unsigned i=0;i<2;++i) {
            const auto d=dev[i];
            // ALSA control 15, inverted field 16, select CSR for startup.
            if (!guard[i].beginDreUnmute() || s.writeReg(d,0x346d,0x21) ||
                !check(s,d,0x346d,0x3f,0x21) || s.updateReg(d,0x3410,1,1) ||
                !check(s,d,0x3410,1,1) || !guard[i].enableGlobalPa(us())) return false;
            enabled|=1u<<i;
        }
        s.mmio.delay(4*1000);
        for(unsigned i=0;i<2;++i) {
            const auto d=dev[i];
            if (!guard[i].finishDreUnmute(us()) || s.updateReg(d,0x346d,1,0) ||
                !check(s,d,0x346d,1,0) || !check(s,d,0x3414,255,0)) return false;
        }
        return true;
    }
    template<class Bus> bool stop(Bus &s,const uint8_t (&dev)[2]) {
        for(unsigned i=0;i<2;++i) {
            const auto d=dev[i];
            const bool dre=s.writeReg(d,0x346d,0x20)==0;
            const bool off=s.writeReg(d,0x3410,0)==0;
            const bool wd=s.writeReg(d,0x344b,0)==0;
            if (dre && off && wd && check(s,d,0x3410,1,0) && check(s,d,0x344b,1,0)) {
                muted|=1u<<i;
                guard[i].muteAndDisablePa();
            } else guard[i].emergencyShutdown();
        }
        return muted==3;
    }
};
}
