// SPDX-License-Identifier: GPL-2.0-only
// Adapt gaokun3/linux iris_firmware.c's video-firmware child device to
// the board's existing ArmSmmu4K transport. The child owns only the
// reserved 5 MiB, never the CPU's RAM, command queues or codec buffers.
#pragma once
#include "GaokunVideoDma.h"
#include "ArmSmmu4KProgram.h"
#include "IrisWrapper.h"

namespace gaokun::video {
struct FirmwareWindow { uint32_t reg, value; };
inline constexpr FirmwareWindow kFirmwareWindows[] = {
#include "IrisWindows.inc"
};
static_assert(IRIS_FW_START_ADDR==0 && kFwRegionSize==0x500000 &&
              kFirmwareWindows[3].value==0x25800000 &&
              kFirmwareWindows[4].value==0x01000000 &&
              kFirmwareWindows[5].value==0x25800000);

inline bool firmwareRouteWrite(unsigned slot, size_t off, uint32_t value) {
    return slot<kSmmuGroups && off==0xc00+4*slot &&
           (value==(0x03000000u|kVideoFwBank) || value==(0x03000000u|kVideoFwCandidate));
}

struct FirmwareDomain {
    static constexpr unsigned bank=kVideoFwCandidate;
    static constexpr unsigned cb=kAperture/2+kPage*bank, attr=kPage+4*bank;
    static constexpr unsigned poolBytes=32768, budget=100000;
    static constexpr unsigned saved=0x03000000u|kVideoFwBank;
    static constexpr unsigned target=0x03000000u|bank;
    const ArmSmmu4KIo &io;
    const SmmuAudit &a;
    BootReport &r;
    uint64_t *cpu;
    uint64_t physical;
    ArmSmmu4KConfig lower{};
    ArmSmmu4KResult tables{};
    ArmSmmu4KContextConfig config{};
    bool programmed=false, touched=false, routed=false;
    unsigned configured=0;

    uint32_t read(unsigned offset) const {
        uint32_t value=0;
        return io.read32(io.cookie,offset,&value) ? UINT32_MAX : value;
    }
    bool put(unsigned offset, uint32_t value) const {
        return !io.write32(io.cookie,offset,value) && !io.barrier(io.cookie) && read(offset)==value;
    }
    // Review the complete route set before each handoff. The kit is
    // never supplied a mapping of CB120. Keep the existing alias mask
    // and PRIVCFG, changing just the context number in one aligned store.
    bool exclusive(uint32_t expected) const {
        if (!a.ok || a.fw.index>=kSmmuGroups || a.fw.smr!=0x84002a02u ||
            a.fw.s2cr!=saved || a.fwClients!=1 || a.fwNested || a.candidateUsed ||
            a.candidateAttr!=kFault || !globalPolicy(a.cr0) ||
            read(0)!=a.cr0 || read(0x48) || read(0x1000+4*kVideoFwBank)!=a.fwAttr ||
            read(0x1800+4*kVideoFwBank)!=1) return false;
        for (unsigned b=0; b<kSmmuBanks; ++b) {
            const auto x=read(0x1000+4*b);
            const auto other=(x>>8)&255;
            if (x==UINT32_MAX || (((x>>16)&3)==3 && (other==bank || other==kVideoFwBank)))
                return false;
        }
        for (unsigned i=0; i<kSmmuGroups; ++i) {
            const auto m=read(0x800+4*i);
            if (m==UINT32_MAX) return false;
            if (!(m>>31)) {
                if (i==a.fw.index) return false;
                continue;
            }
            const auto s=read(0xc00+4*i);
            if (s==UINT32_MAX || read(0x800+4*i)!=m) return false;
            if (i==a.fw.index) {
                if (m!=a.fw.smr || s!=expected) return false;
                continue;
            }
            if ((((s>>16)&3)==0 && ((s&255)==bank || (s&255)==kVideoFwBank)) ||
                smrMatchesSid(m,kSmmuSidFw) || smrMatchesSid(m,kSmmuSidFw|kSmmuSidMask) ||
                smrMatchesSid(m,kSmmuSidArp) || smrMatchesSid(m,kSmmuSidArp|kSmmuSidMask))
                return false;
        }
        return read(0x800+4*a.fw.index)==a.fw.smr && read(0xc00+4*a.fw.index)==expected;
    }

    int prepare() {
        r.fwPhase=1;
        if (!r.separate || !exclusive(saved) || read(attr)!=kFault || read(attr+0x800) ||
            (read(cb)&1) || (read(cb+0x58)&kContextFaults) || !physical || !cpu) return -200;
        // As on Linux: IOMMU_READ | IOMMU_WRITE | IOMMU_PRIV, no
        // IOMMU_NOEXEC for the VPU's own hash-checked instruction stream.
        lower={32,36,physical,kFwRegionSize/kPage};
        constexpr ArmSmmu4KRange range{IRIS_FW_START_ADDR,kFwRegionPa,kFwRegionSize,
            ArmSmmu4KRead|ArmSmmu4KWrite|ArmSmmu4KPrivileged|ArmSmmu4KExecute,0,2};
        r.fwResult=ArmSmmu4KBuild(&lower,&range,1,cpu,poolBytes/kPage,&tables);
        r.fwLeaves=unsigned(tables.leaf_pages);
        if (r.fwResult || r.fwLeaves!=kFwRegionSize/kPage || tables.table_pages!=5 ||
            tables.mair!=0xff44 || io.barrier(io.cookie)) return -201;
        config.lower=&lower;
        config.lower_tables=&tables;
        config.asid=bank;
        ArmSmmu4KProgramResult result{};
        r.fwPhase=2;
        r.fwResult=ArmSmmu4KProgramDisabledContext(&io,bank,&config,budget,&result);
        touched=result.writes!=0;
        if (r.fwResult) {
            r.retained=touched && result.must_retain_tables;
            return -202;
        }
        programmed=true;
        return 0;
    }

    bool healthy() {
        ArmSmmu4KProgramResult result{};
        r.fwResult=ArmSmmu4KObserveOwnedContext(&io,bank,&config,&result);
        r.fwFault=read(cb+0x58);
        return !r.fwResult && !(r.fwFault&kContextFaults) && !read(0x48);
    }

    template<class Hw> static bool reset(const Hw &hw) {
        return hw.read(WRAPPER_TZ_XTSS_SW_RESET)==WRAPPER_XTSS_SW_RESET_BIT;
    }
    template<class Hw> int connect(Hw &hw) {
        r.fwPhase=3;
        if (!programmed || !reset(hw) || !healthy() || !exclusive(saved)) return -203;
        for (const auto &w:kFirmwareWindows) if (hw.read(w.reg)) return -204;
        const auto off=0xc00+4*a.fw.index;
        if (!reset(hw) || read(off)!=saved) return -205;
        routed=true; // even a failed readback may have changed the route
        return put(off,target) && exclusive(target) && healthy() ? 0 : -206;
    }

    template<class Hw> int start(Hw &hw) {
        r.fwPhase=4;
        if (!routed || !reset(hw) || !exclusive(target) || !healthy()) return -207;
        for (const auto &w:kFirmwareWindows) {
            if (!reset(hw) || hw.read(w.reg)) return -208;
            ++configured;
            hw.write(w.reg,w.value);
            if (hw.read(w.reg)!=w.value) return -209;
        }
        if (!reset(hw) || !healthy()) return -210;
        r.fwPhase=5;
        r.live=true;
        hw.write(WRAPPER_TZ_XTSS_SW_RESET,0);
        return hw.read(WRAPPER_TZ_XTSS_SW_RESET)==0 ? 0 : -211;
    }

    template<class Hw> bool stop(Hw &hw) {
        if (r.live) {
            hw.write(WRAPPER_TZ_XTSS_SW_RESET,WRAPPER_XTSS_SW_RESET_BIT);
            if (!reset(hw)) return false;
            r.live=false;
        }
        return true;
    }

    // An uncertain reset or DMA drain preserves mappings and backing
    // storage for reboot. Never recycle a table still visible to a master.
    template<class Hw> bool finish(Hw &hw) {
        if (r.live || r.retained || r.noc) return false;
        if (routed) {
            if (!reset(hw)) return false;
            const auto off=0xc00+4*a.fw.index;
            const auto prior=read(off);
            if (prior!=target && prior!=saved) return false;
            if (!exclusive(prior)) return false;
            while (configured) {
                const auto &w=kFirmwareWindows[--configured];
                const auto old=hw.read(w.reg);
                if (!old) continue;
                if (old!=w.value || !reset(hw)) return false;
                hw.write(w.reg,0);
                if (hw.read(w.reg)) return false;
            }
            if (!reset(hw) || read(off)!=prior ||
                (prior==target && !put(off,saved)) || !exclusive(saved)) return false;
            routed=false;
        }
        if (programmed) {
            if (!exclusive(saved) || !healthy()) return false;
            ArmSmmu4KProgramResult result{};
            r.fwResult=ArmSmmu4KDisableOwnedContext(&io,bank,&config,budget,&result);
            if (r.fwResult || result.must_retain_tables || !result.disabled_verified) return false;
            programmed=false;
        }
        if (touched && ((read(cb)&1) || !put(attr,kFault) || !put(attr+0x800,0) ||
                        !exclusive(saved))) return false;
        r.restored=touched;
        return true;
    }
};
} // namespace gaokun::video
