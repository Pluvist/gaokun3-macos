// SPDX-License-Identifier: GPL-2.0-only
// Powered VPU2 observations. Register names come from the pinned Linux
// iris_firmware.c. Only read-only buses are supplied by the caller.
#pragma once
#include "GaokunVideoDma.h"
#include "GaokunVideoPower.h"
#include "IrisWrapper.h"

namespace gaokun::video {
static_assert(WRAPPER_TZ_BASE_OFFS == kIrisWrapperTzBase &&
              WRAPPER_NONPIX_END_ADDR + 4 <= kIrisSize);
struct FirmwareSurvey {
    uint32_t fwAttr2=0, ctl=0, fsr=0;
    uint32_t candidateAttr2=0, candidateCtl=0, candidateFsr=0;
    uint32_t count=0, reset=0, windows[6]{};
    uint64_t ttbr=0;
    bool attempted=false, contextRead=false, candidateRead=false;

    template<class Bus>
    int read(unsigned stage, const Snapshot &s, const SmmuAudit &a, Bus &gr, Bus &cb, Bus &wrapper) {
        *this = {};
        if ((stage!=3 && stage!=4) || !firmwareRoute(a) || !globalPolicy(a.cr0) ||
            !s.irisRead || s.irisHwVersion!=0x60100608 || s.irisCorePwrStat!=2 ||
            s.irisIntrStatus || s.irisSciacmdArg0 || a.fw.index>=kSmmuGroups) return -180;
        attempted=true;
        if (!gr.map(kAppsSmmuBasePa,kAppsSmmuGrSize)) return -181;
        auto stable=[&] {
            return gr.read(0)==a.cr0 && !gr.read(0x48) &&
                   gr.read(0x800+4*a.fw.index)==a.fw.smr &&
                   gr.read(0xc00+4*a.fw.index)==a.fw.s2cr &&
                   gr.read(0x1000+4*kVideoFwBank)==a.fwAttr &&
                   gr.read(0x1000+4*kVideoFwCandidate)==a.candidateAttr;
        };
        if (!stable()) return -182;
        fwAttr2=gr.read(0x1800+4*kVideoFwBank);
        candidateAttr2=gr.read(0x1800+4*kVideoFwCandidate);
        if (fwAttr2==UINT32_MAX || candidateAttr2==UINT32_MAX) return -183;
        const auto map=[&](unsigned bank) {
            return cb.map(kAppsSmmuBasePa+kAperture/2+kPage*bank,kPage);
        };
        // The board's dedicated firmware stream uses a direct S2 context
        // (VMID 12). Its control registers can be observed independently
        // of the VPU registers. No page walks, writes or stream changes.
        const auto type=(a.fwAttr>>16)&3;
        const bool firmwareS2=a.fwAttr==0x0c && fwAttr2==1;
        if ((type==1 || type==2 || firmwareS2) && a.fwClients==1 && !a.fwNested) {
            if (!map(kVideoFwBank)) return -184;
            ctl=cb.read(0);
            if (ctl==UINT32_MAX) return -185;
            const auto hi=cb.read(0x24), lo=cb.read(0x20);
            fsr=cb.read(0x58);
            if (hi==UINT32_MAX || lo==UINT32_MAX || fsr==UINT32_MAX ||
                cb.read(0x24)!=hi || cb.read(0x20)!=lo || cb.read(0)!=ctl) return -186;
            ttbr=(uint64_t(hi)<<32)|lo;
            contextRead=true;
        }
        if (!a.candidateUsed && a.candidateAttr==kFault && !candidateAttr2) {
            if (!map(kVideoFwCandidate)) return -187;
            candidateCtl=cb.read(0);
            if (candidateCtl==UINT32_MAX) return -188;
            candidateFsr=cb.read(0x58);
            if (candidateFsr==UINT32_MAX) return -188;
            candidateRead=true;
        }
        if (!stable()) return -189;
        if (stage==3) return 0;
        // A readable register does not establish ownership or writability.
        if (a.fwNested || a.fwClients!=1 || (contextRead && (fsr&kContextFaults)))
            return -190;
        if (!wrapper.map(kIrisBasePa,kIrisSize)) return -191;
        reset=wrapper.read(WRAPPER_TZ_XTSS_SW_RESET);
        if (reset==UINT32_MAX) return -192;
        const unsigned offsets[] = {WRAPPER_FW_START_ADDR, WRAPPER_FW_END_ADDR,
            WRAPPER_CPA_START_ADDR, WRAPPER_CPA_END_ADDR,
            WRAPPER_NONPIX_START_ADDR, WRAPPER_NONPIX_END_ADDR};
        for (const auto off : offsets) {
            const auto value=wrapper.read(off);
            if (value==UINT32_MAX) return -193;
            windows[count++]=value;
        }
        return wrapper.read(WRAPPER_TZ_XTSS_SW_RESET)==reset && stable() ? 0 : -194;
    }

    // The previous firmware context must be exclusive to the two
    // aliases of this idle engine. Its whole register page stays read-only.
    bool idleForChild(const SmmuAudit &a) const {
        if (!attempted || !contextRead || !candidateRead || count!=6 ||
            !firmwareRoute(a) || a.fwClients!=1 || a.fwNested || a.arp.hits ||
            a.fw.index>=kSmmuGroups || a.fwAttr!=12 || fwAttr2!=1 ||
            !(ctl&1) || !ttbr || (fsr&kContextFaults) || a.candidateUsed ||
            a.candidateAttr!=kFault || candidateAttr2 || (candidateCtl&1) ||
            (candidateFsr&kContextFaults) || reset!=1) return false;
        for (auto value : windows) if (value) return false;
        return true;
    }

    int format(char *out, size_t bytes, const SmmuAudit &a) const {
        if (!attempted) return 0;
        const int n=snprintf(out,bytes,
            " fwcb=%u/%u/%u fattr=%x/%x fctl=%x ffsr=%x ftable=%u"
            " cb102=%u/%u/%x/%x/%x/%x wr=%u reset=%x fwlim=%x/%x cpa=%x/%x np=%x/%x",
            unsigned(contextRead),a.fwClients,unsigned(a.fwNested),a.fwAttr,fwAttr2,ctl,fsr,unsigned(ttbr!=0),
            unsigned(candidateRead),unsigned(a.candidateUsed),a.candidateAttr,candidateAttr2,candidateCtl,
            candidateFsr,count,reset,windows[0],windows[1],windows[2],windows[3],windows[4],windows[5]);
        return n>0 && size_t(n)<bytes ? n : -1;
    }
};
} // namespace gaokun::video
