// SPDX-License-Identifier: BSD-2-Clause-Patent
// AudioReach capture uses its own slots. Validate each completion once.
#pragma once
#include "GaokunAdspBoard.h"
#include "GaokunAdspGraph.h"

namespace gaokun::adsp_board {
struct MicPeriod {
    static constexpr uint32_t frames=480, bytes=frames*sizeof(int16_t);
    uint64_t address;
    uint32_t handle,token;

    uint32_t request(uint8_t *out,uint32_t capacity) const {
        if (!out || !address || (address&4095) || !handle || !token) return 0;
        return ar_read(out,capacity,kGraphPort,token,address,handle,bytes);
    }

    struct Samples { uint32_t offset, frames; };
    enum class Result { Ignore, Error, Complete };
    Result complete(const uint8_t *msg,uint32_t length,Samples &samples) const {
        samples={};
        GprPacket p{};
        if (!msg || !token || !handle || !address || (address&4095) ||
            gpr_decode(msg,length,&p)!=GprOk || p.size!=length ||
            p.src_domain!=GPR_DOMAIN_ADSP || p.dst_domain!=GPR_DOMAIN_APPS ||
            p.src_port!=AR_IID_REC_SHMEM || p.dst_port!=kGraphPort ||
            p.token!=token) return Result::Ignore;
        ArAnswer a{};
        if (p.opcode==GPR_OP_BASIC_RESULT && ar_parse(msg,length,&a)==ArBasicResult &&
            a.result_opcode==AR_OP_READ && a.status) return Result::Error;
        if (p.opcode!=AR_OP_READ_DONE) return Result::Ignore;
        // Real 8280 firmware sends 56 bytes: R35 and sheng correctly put
        // the timestamp at +20. The 60-byte Linux layout inserts an offset
        // there. Both end with a 20-byte metadata block, never requested.
        if ((p.payload_bytes!=56 && p.payload_bytes!=60) ||
            ar_parse(msg,length,&a)!=ArReadDone || a.status || a.handle!=handle ||
            a.address!=address || !a.data_bytes) return Result::Error;
        const auto *metadata=p.payload+p.payload_bytes-20;
        if (readLe32(metadata) || readLe32(metadata+16)) return Result::Error;
        const auto offset=p.payload_bytes==56 ? 0u : readLe32(p.payload+20);
        if (((offset|a.data_bytes)&1) || offset>=bytes || a.data_bytes>bytes-offset)
            return Result::Error;
        samples={offset,a.data_bytes/2};
        return Result::Complete;
    }
};

// A READ reserves a slot until its reply has been consumed. Keep completions
// in submission order even if a single GLINK poll returns several at once.
struct MicQueue {
    static constexpr unsigned slots=8, stride=4096, depth=4;
    MicPeriod tickets[slots]{};
    MicPeriod::Samples ready[slots]{};
    uint32_t sent=0,done=0,error=0,wireSize=0,status=0;
    uint32_t outstanding() const { return sent-done; }
    // pop() calls the publisher before retiring the head. Count that
    // reply and only its contiguous successors, including short READs.
    unsigned readyFrames() const {
        unsigned frames=0;
        for (unsigned n=0;n<outstanding();++n) {
            const auto count=ready[(done+n)%slots].frames;
            if (!count) break;
            frames+=count;
        }
        return frames;
    }
    bool push(MicPeriod period) {
        const auto i=sent%slots;
        if (error || !period.token || !period.handle || !period.address || (period.address&4095) ||
            outstanding()>=depth || tickets[i].token) return false;
        for (const auto &t:tickets)
            if (t.token==period.token || t.address==period.address) return false;
        tickets[i]=period;
        ++sent;
        return true;
    }
    bool consume(const uint8_t *msg,uint32_t size) {
        if (!outstanding() || error) return false;
        GprPacket p{};
        if (!msg || gpr_decode(msg,size,&p)!=GprOk) return false;
        for (unsigned i=0;i<slots;++i) {
            if (!tickets[i].token || tickets[i].token!=p.token || ready[i].frames) continue;
            MicPeriod::Samples samples{};
            const auto rc=tickets[i].complete(msg,size,samples);
            if (rc==MicPeriod::Result::Ignore) return false;
            wireSize=p.payload_bytes;
            if (rc!=MicPeriod::Result::Complete) {
                error=1;
                status=wireSize>=4?readLe32(p.payload):UINT32_MAX;
            } else ready[i]=samples;
            return true;
        }
        return false;
    }
    template<class Copy> bool pop(Copy copy) {
        unsigned i=done%slots;
        if (error || !ready[i].frames) return false;
        copy(i,ready[i]);
        ready[i]={};tickets[i]={};++done;
        return true;
    }
};
} // namespace gaokun::adsp_board
