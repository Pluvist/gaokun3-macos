// SPDX-License-Identifier: BSD-2-Clause-Patent
// Q6APM (sc8280xp.dtsi and R35 GaokunAudio.cpp). Each direction has its own
// bounded window of eight non-executable pages. Never write-enable playback.
#pragma once
#include "GaokunVideoDma.h"
#include "IrisStreams.h"

namespace gaokun::adsp_board {
struct AudioMapResult {
    uint32_t phase=0, slot=video::kSmmuGroups, leaves=0, ack=0, status=0, fault=0;
    bool pending=false, retained=false, restored=false;
};
enum class AudioAccess { Playback, Capture, Duplex };
struct AudioDma {
    static constexpr uint32_t sid=0xc01, bank=103, iova=0x10200000;
    static constexpr uint64_t address=(uint64_t(sid&15)<<32)|iova;
    static constexpr uint32_t bytes=8*4096, pool=16384;
    static constexpr uint32_t context=video::kAperture/2+bank*video::kPage;
    static constexpr uint32_t attr=video::kPage+4*bank, budget=100000;
    static_assert(bank!=video::kVideoBank && bank!=video::kVideoFwCandidate && bank!=100);
    static bool available(const video::StreamSurvey &s) {
        return s.complete && s.sid==sid && s.bank==bank && !s.matches &&
               !s.users && !s.nested && s.attr==video::kFault && !s.attr2;
    }
    static bool allows(unsigned slot,uint32_t old,size_t off,uint32_t value) {
        if (slot>=video::kSmmuGroups || (old && old!=video::kFault)) return false;
        if (off==0x800+4*slot) return !value || value==(0x80000000u|sid);
        if (off==0xc00+4*slot) return value==video::kFault || value==bank || value==old;
        return false;
    }

    const ArmSmmu4KIo &io;
    AudioMapResult &r;
    uint64_t *cpu;
    uint64_t tablePa, dataPa;
    AudioAccess access=AudioAccess::Playback;
    ArmSmmu4KConfig lower{};
    ArmSmmu4KResult result{};
    ArmSmmu4KContextConfig config{};
    ArmSmmu4KStreamState streams{};
    uint32_t saved=0, policy=0;
    bool armed=false, programmed=false;

    uint32_t read(size_t off) const {
        uint32_t value=0;
        return io.read32(io.cookie,off,&value) ? UINT32_MAX : value;
    }
    bool put(size_t off,uint32_t value) const {
        return !io.write32(io.cookie,off,value) && !io.barrier(io.cookie) && read(off)==value;
    }
    bool stable() const {
        if (read(0)!=policy || read(0x48)) return false;
        // Exact stream checks alone cannot detect an indirect S2 user.
        for (unsigned i=0;i<video::kSmmuBanks;++i) {
            const auto c=read(0x1000+i*4);
            if (c==UINT32_MAX || (((c>>16)&3)==3 && ((c>>8)&255)==bank)) return false;
        }
        return true;
    }
    bool healthy() {
        ArmSmmu4KProgramResult verified{};
        r.fault=read(context+0x58);
        return !(r.fault&video::kContextFaults) && stable() &&
               !ArmSmmu4KObserveOwnedContext(&io,bank,&config,&verified);
    }
    bool build() {
        constexpr uint64_t limit=1ULL<<36;
        const unsigned span=access==AudioAccess::Duplex?2*bytes:bytes;
        if (!cpu || !tablePa || !dataPa || ((tablePa|dataPa)&0x3fff) ||
            tablePa>limit-pool || dataPa>limit-span ||
            (tablePa<dataPa+span && dataPa<tablePa+pool)) return false;
        lower={32,36,tablePa,span/video::kPage};
        // R35 maps one 64 KiB handle for concurrent streams. Keep the
        // speaker half read-only even when the DSP writes to the second.
        const ArmSmmu4KRange ranges[]={
            {iova,dataPa,bytes,ArmSmmu4KRead,0,2},
            {iova+bytes,dataPa+span-bytes,bytes,ArmSmmu4KRead|ArmSmmu4KWrite,0,2}
        };
        if (ArmSmmu4KBuild(&lower,ranges+(access==AudioAccess::Capture),span/bytes,
                           cpu,pool/video::kPage,&result)) return false;
        r.leaves=unsigned(result.leaf_pages);
        if (r.leaves!=span/video::kPage || result.table_pages!=3 || result.mair!=0xff44 || io.barrier(io.cookie)) return false;
        config.lower=&lower;config.lower_tables=&result;config.asid=bank;
        return true;
    }
    bool finish() {
        if (r.pending || r.retained || streams.poisoned || !stable()) return false;
        ArmSmmu4KStreamResult checked{};
        if (streams.attached && (!healthy() ||
            ArmSmmu4KObserveStreams(&io,&streams,&config,&checked) ||
            ArmSmmu4KFaultStreams(&io,&streams,&checked))) return false;
        if (programmed) {
            ArmSmmu4KProgramResult off{};
            if (!healthy() || ArmSmmu4KDisableOwnedContext(&io,bank,&config,budget,&off) ||
                off.must_retain_tables || !off.disabled_verified || (read(context)&1) ||
                !put(attr,video::kFault) || !put(attr+0x800,0)) return false;
        }
        if (armed) {
            const auto at=4*r.slot;
            const auto match=read(0x800+at);
            if (read(0xc00+at)!=video::kFault ||
                (match && (match!=(0x80000000u|sid) || !put(0x800+at,0))) ||
                !put(0xc00+at,saved)) return false;
        }
        return read(attr)==video::kFault && !read(attr+0x800) && stable();
    }

    // The caller holds the board media lease. The ID is an exact
    // match, and the DSP stream has never been prepared or started.
    template<class Map> int probe(const video::StreamSurvey &s,uint32_t cr0,uint32_t slot,uint32_t original,Map map) {
        if (r.phase || r.retained) return -1;
        r.phase=1;
        if (!available(s) || !video::globalPolicy(cr0) || slot>=video::kSmmuGroups) return -2;
        r.slot=slot;policy=cr0;
        const auto at=4*slot;
        saved=original;
        if (read(0xc00+at)!=saved || !stable() || read(0x800+at) || (saved && saved!=video::kFault) ||
            read(attr)!=video::kFault || read(attr+0x800) ||
            (read(context)&1) || (read(context+0x58)&video::kContextFaults)) return -3;
        if (!build()) return -4;
        auto run=[&]() -> int {
            r.phase=2;
            if (read(0x800+at) || read(0xc00+at)!=saved || !stable()) return -5;
            armed=true;
            if (!put(0xc00+at,video::kFault)) return -6;
            ArmSmmu4KStream stream{slot,sid};
            ArmSmmu4KStreamResult sr{};
            if (ArmSmmu4KCheckFaultedStreams(&io,&stream,1,bank,&sr)) return -7;
            r.phase=3;
            ArmSmmu4KProgramResult pr{};
            if (ArmSmmu4KProgramDisabledContext(&io,bank,&config,budget,&pr)) {
                r.retained=pr.writes || pr.must_retain_tables;
                return -8;
            }
            programmed=true;
            r.phase=4;
            if (!healthy() || ArmSmmu4KAttachStreams(&io,&streams,&stream,1,bank,&config,&sr) ||
                ArmSmmu4KObserveStreams(&io,&streams,&config,&sr)) return -9;
            r.phase=5;
            const int rc=map(r);
            if (rc || r.ack!=3 || r.pending) return -10;
            r.phase=6;
            return 0;
        };
        const auto rc=run();
        if (r.ack==1) r.pending=true;
        if (armed) {
            r.restored=finish();
            if (!r.restored) r.retained=true;
        }
        if (r.retained) return -11;
        return rc;
    }
};
using MapProbe=int (*)(AudioMapResult &,void *);
struct DuplexDma {
    static constexpr uint32_t bytes=2*AudioDma::bytes;
    static constexpr uint64_t address=AudioDma::address;
};
struct CaptureDma {
    static constexpr uint32_t bytes=AudioDma::bytes;
    static constexpr uint64_t address=AudioDma::address+bytes; // R35 kCapDmaOffset
};
int withPcmDma(const video::StreamSurvey &,AudioMapResult &,MapProbe,AudioAccess);
inline int probePlaybackDma(const video::StreamSurvey &s,AudioMapResult &r,MapProbe work) {
    return withPcmDma(s,r,work,AudioAccess::Playback);
}
} // namespace gaokun::adsp_board
