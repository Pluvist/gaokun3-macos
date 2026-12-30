// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>
#include "QcomAudioReach.h"
#include "QcomGpr.h"

namespace gaokun::adsp_board {
// Board R35's two hardware votes, and only the VA/WSA dependencies
// in sc8280xp.dtsi. No RX, capture, GPIO or PA programming.
struct Request {
    uint32_t id;
    bool clock;
    uint32_t encode(uint8_t *out,uint32_t bytes,uint32_t token,bool enable) const {
        return clock ? ar_prm_clock(out,bytes,AR_PRM_IID,token,id,enable ? 19200000 : 0) :
                       ar_prm_vote(out,bytes,AR_PRM_IID,token,id,enable);
    }
};
inline constexpr Request resources[]={
    {AR_HW_MACRO,false},{AR_HW_DCODEC,false},
    {AR_CLK_TX_CORE_MCLK,true},{AR_CLK_TX_CORE_NPL_MCLK,true},
    {AR_CLK_WSA_CORE_TX_MCLK,true},{AR_CLK_WSA_CORE_TX_2X_MCLK,true}
};
struct PrmReply {
    uint32_t token=0, expected=0, status=UINT32_MAX;
    bool done=false;
    bool consume(const uint8_t *data,uint32_t length) {
        if (done || !expected) return false;
        GprPacket p{};
        ArAnswer a{};
        if (gpr_decode(data,length,&p)!=GprOk || p.size!=length ||
            p.src_domain!=GPR_DOMAIN_ADSP || p.dst_domain!=GPR_DOMAIN_APPS ||
            p.src_port!=AR_PRM_IID || p.dst_port!=AR_PRM_IID || p.token!=token) return false;
        const int result=ar_parse(data,length,&a);
        if (result==ArBasicResult) {
            const auto request=expected==AR_OP_PRM_REQUEST_DONE ? AR_OP_PRM_REQUEST : AR_OP_PRM_RELEASE;
            if (a.result_opcode!=request || !a.status) return false;
        } else if (result!=ArPrmDone || a.opcode!=expected) return false;
        status=a.status;
        done=true;
        return true;
    }
};
struct ClockVotes {
    uint32_t acquired=0, released=0, failed=0, status=0, pending=0;
    bool uncertain() const {return pending || acquired!=released;}
    template<class Rpc,class Inspect>
    int run(Rpc rpc, Inspect inspect) {
        if (uncertain()) return -1;
        *this={};
        unsigned count=0;
        int rc=0;
        auto call=[&](unsigned i,bool vote) {
            bool sent=false;
            uint32_t st=UINT32_MAX;
            const int err=rpc(resources[i],vote,st,sent);
            if (err) {
                if (!failed) {failed=resources[i].id;status=st;}
                if (sent && st==UINT32_MAX) pending |= 1U<<i;
            }
            return err;
        };
        while (count<sizeof(resources)/sizeof(resources[0])) {
            rc=call(count,true);
            if (rc) break;
            acquired|=1U<<count;
            ++count;
        }
        if (!rc) rc=inspect();
        while (count) {
            --count;
            int err=call(count,false);
            if (!err) released|=1U<<count;
            else if (!rc) rc=err;
        }
        return rc;
    }
};
} // namespace gaokun::adsp_board

namespace gaokun::adsp_board {
// R35 clock path only. Do not touch PA, codec reset GPIOs, pins, routes
// or SoundWire device registers. The controller is mapped read-only.
struct WsaClocks {
    struct Step {unsigned block, offset, mask, value;};
    static constexpr Step plan[]={
#include "WsaClockSteps.inc"
    };
    static constexpr unsigned count=sizeof(plan)/sizeof(plan[0]);
    static_assert(count==7 && plan[1].offset==4 && plan[1].block==0 &&
                  plan[1].mask==3 && plan[1].value==1);
    unsigned changed=0, failure=0;
    uint32_t generation=0, parameters=0, expected=0, seen=0;
    bool restored=false;
    unsigned freqBefore=0, freqRunning=0;

    template<class Io> int inspect(Io &io) {
        return withClocks(io, [] { return 0; });
    }
    template<class Io,class Worker> int withClocks(Io &io,Worker work) {
        uint32_t saved[count]{};
        for (unsigned i=0;i<count;++i) {
            const auto &step=plan[i];
            const auto v=io.read(step.block,step.offset);
            if (v==UINT32_MAX ||
                ((step.offset==0 || step.offset==4 || step.offset==8) && (v&3))) {
                failure=1+i;
                seen=v;
                return -1;
            }
            saved[i]=v;
        }
        int rc=0;
        for (unsigned i=0;i<count;++i) {
            const auto &step=plan[i];
            const auto x=saved[i], mask=step.mask;
            const uint32_t target=(x&~mask)|step.value;
            const auto now=io.read(step.block,step.offset);
            if (now!=x) {failure=1+i; expected=x; seen=now; rc=-2; break;}
            if (x==target) continue;
            changed|=1u<<i;
            // lpass-va-macro.c va_clk_rsc_fs_gen_request and R35 both
            // clear the VA frame counter before broadcasting FS. Bit 1
            // here is FS_COUNTER_CLR, independent of the WSA SWR reset.
            if (i==1) {
                io.write(0,4,x|3u);
                io.delay(20);
            }
            io.write(step.block,step.offset,target);
            uint32_t actual=io.read(step.block,step.offset);
            for (unsigned wait=0;actual!=target && actual!=UINT32_MAX && wait<25;++wait) {
                io.delay(10);
                actual=io.read(step.block,step.offset);
            }
            // R35 and wsa_macro_mclk_enable both program TOP_FREQ_MCLK
            // before MCLK_CONTROL. On v2.1 this selector can read zero
            // with MCLK gated. Never relax readback of a clock enable.
            if (i==3 && step.block==1 && step.offset==0x88 && x==0 && target==1) {
                freqBefore=actual;
                if (actual==0) continue;
            }
            if (actual!=target) {
                failure=1+i; expected=target; seen=actual; rc=-3;
                break;
            }
        }
        if (!rc) {
            io.delay(100);
            freqRunning=io.read(1,0x88);
            if (freqRunning>1) {failure=4;expected=1;seen=freqRunning;rc=-3;}
        }
        if (!rc) {
            generation=io.read(2,0);
            if (generation==0 || generation==UINT32_MAX) {failure=count+1;rc=-4;}
            else {
                parameters=io.read(2,0x100);
                if (!parameters || parameters==UINT32_MAX) {failure=count+2;rc=-5;}
            }
        }
        if (!rc) rc=work();
        restored=true;
        for (unsigned i=count;i;) {
            --i;
            if (!(changed&(1u<<i))) continue;
            const auto &step=plan[i];
            const auto now=io.read(step.block,step.offset);
            if (now==saved[i]) continue;
            const auto target=(saved[i]&~step.mask)|step.value;
            if (now!=target && !(i==1 && now==(saved[i]|3))) {restored=false;continue;}
            io.write(step.block,step.offset,saved[i]);
            if (io.read(step.block,step.offset)!=saved[i]) restored=false;
        }
        return restored ? rc : -6;
    }
};
} // namespace gaokun::adsp_board
