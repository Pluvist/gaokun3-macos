// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "GaokunAdspGraph.h"

namespace gaokun::adsp_board {
// R35 uses 10 ms stereo periods and four in flight. An APPS token
// identifies one wired slot until that WRITE_DONE has arrived.
struct PcmQueue {
    static constexpr unsigned frames=480, bytes=frames*2*2, stride=4096, slots=8, depth=4;
    uint32_t tokens[slots]{};
    uint32_t count=0,sent=0,done=0,failed=0,last=0;
    uint32_t handle=0;
    uint64_t base=0;
    bool consume(const uint8_t *data,uint32_t size) {
        if (!handle || !count) return false;
        GprPacket p{};
        ArAnswer a{};
        if (gpr_decode(data,size,&p)!=GprOk || p.size!=size || p.src_domain!=GPR_DOMAIN_ADSP ||
            p.dst_domain!=GPR_DOMAIN_APPS || p.dst_port!=kGraphPort ||
            p.src_port!=AR_IID_PLAY_SHMEM || !p.token) return false;
        for (unsigned i=0;i<slots;++i) {
            if (tokens[i]!=p.token) continue;
            const int kind=ar_parse(data,size,&a);
            last=a.opcode;
            if (kind!=ArWriteDone || a.handle!=handle || a.address!=base+i*stride) {
                failed=a.status ? a.status : UINT32_MAX;
                return true;
            }
            tokens[i]=0;
            --count;
            if (a.status) failed=a.status;
            else ++done;
            return true;
        }
        return false;
    }
    unsigned slot() const { return sent%slots; }
    uint32_t packet(uint8_t *out,uint32_t cap,uint32_t token) const {
        if (!handle || !base || !token || failed || count>=depth || tokens[slot()]) return 0;
        return ar_write(out,cap,kGraphPort,token,base+slot()*stride,handle,bytes);
    }
    void accepted(uint32_t token) {tokens[slot()]=token;++sent;++count;}
};
} // namespace gaokun::adsp_board
