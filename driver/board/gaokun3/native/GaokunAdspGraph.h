// SPDX-License-Identifier: BSD-2-Clause-Patent
// SC8280XP R35 playback and capture graph and acknowledged memory leases.
#pragma once
#include "QcomAudioReach.h"
#include "QcomGpr.h"

namespace gaokun::adsp_board {
constexpr uint32_t kGraphPort=0x2002u; // R35 kAudioGprPort

struct GraphReply {
    uint32_t token=0, source=0, expected=0, status=UINT32_MAX;
    bool done=false;
    uint32_t handle=0;
    bool consume(const uint8_t *data,uint32_t size) {
        if (!expected || done || !data) return false;
        GprPacket p{};
        ArAnswer a{};
        if (gpr_decode(data,size,&p)!=GprOk || p.size!=size ||
            p.src_domain!=GPR_DOMAIN_ADSP || p.dst_domain!=GPR_DOMAIN_APPS ||
            p.dst_port!=kGraphPort || p.src_port!=source || p.token!=token) return false;
        const auto kind=ar_parse(data,size,&a);
        if (expected==AR_OP_MEM_MAP && kind==ArMapped && a.handle) {
            handle=a.handle;
        } else if (kind!=ArBasicResult || a.result_opcode!=expected ||
                   (expected==AR_OP_MEM_MAP && !a.status)) return false;
        status=a.status;
        done=true;
        return true;
    }
};

// The service owns the fixed 32 KiB slot region. Keep it pinned on
// an uncertain map, or until a matching positive UNMAP acknowledgement.
template<class Layout,class Report,class Exchange,class Consume>
int withAudioMap(Report &r,uint32_t &token,GraphReply &reply,Exchange exchange,Consume consume) {
    int rc=0;
    if (r.pending || r.ack || r.retained) return -1;
    uint32_t handle=0;
    for (unsigned i=0;i<2;++i) {
        uint8_t packet[96]{};
        if (!++token) ++token;
        reply={token,AR_APM_IID,i ? AR_OP_MEM_UNMAP : AR_OP_MEM_MAP};
        const uint32_t n=i ? ar_unmap(packet,sizeof(packet),kGraphPort,token,handle) :
            ar_map(packet,sizeof(packet),kGraphPort,token,Layout::address,Layout::bytes);
        bool sent=false;
        r.status=UINT32_MAX;
        if (!n || exchange(packet,n,reply,r.status,sent) || !sent || !reply.done || r.status) {
            r.pending=i || (sent && !reply.done);
            return -2;
        }
        if (!i) {
            handle=reply.handle;
            if (!handle) {r.pending=true;return -3;}
        }
        r.ack|=1u<<i;
        if (!i) {
            rc=consume(handle);
            if (r.pending || r.retained) return rc ? rc : -4;
        }
    }
    return rc;
}
template<class Layout,class Report,class Exchange>
int mapAndRelease(Report &r,uint32_t &token,GraphReply &reply,Exchange exchange) {
    return withAudioMap<Layout>(r,token,reply,exchange,[](uint32_t) {return 0;});
}

struct PlaybackGraph {
    enum Step : unsigned {Speaker=1, Interface, Stream, Convert, Format, CloseStream, CloseSpeaker};
    uint32_t confirmed=0, opened=0, closed=0, pending=0;
    uint32_t failed=0, status=0;
    bool uncertain() const {return pending || opened!=closed;}
    static uint32_t build(uint8_t *pkt,uint32_t n,uint32_t token,Step step,bool capture=false) {
        if (capture) {
            const ArFormat mono{48000,16,1};
            switch (step) {
            case Speaker: return ar_open_va_mic_device(pkt,n,kGraphPort,token);
            case Interface: return ar_config_va_mic_device(pkt,n,kGraphPort,token,&mono,1);
            case Stream: return ar_open_capture_stream(pkt,n,kGraphPort,token);
            case Convert: return ar_config_capture_stream(pkt,n,kGraphPort,token,&mono);
            case Format: return 0; // No playback-only shmem format on the read endpoint.
            case CloseStream:
            case CloseSpeaker:
                return ar_graph_command(pkt,n,kGraphPort,token,AR_OP_GRAPH_CLOSE,
                                        step==CloseStream ? AR_SG_REC : AR_SG_MIC);
            }
        }
        const ArFormat fmt{48000,16,2};
        switch (step) {
        case Speaker: return ar_open_wsa_speaker_device(pkt,n,kGraphPort,token);
        case Interface: return ar_config_wsa_speaker_device(pkt,n,kGraphPort,token,&fmt,3);
        case Stream: return ar_open_playback_stream(pkt,n,kGraphPort,token);
        case Convert: return ar_config_playback_stream(pkt,n,kGraphPort,token,&fmt);
        case Format: return ar_config_playback_shmem(pkt,n,kGraphPort,token,&fmt);
        case CloseStream:
        case CloseSpeaker:
            return ar_graph_command(pkt,n,kGraphPort,token,AR_OP_GRAPH_CLOSE,
                                    step==CloseStream ? AR_SG_PLAY : AR_SG_SPEAKER);
        }
        return 0;
    }
    template<class Rpc> int run(uint32_t &token,Rpc rpc) {
        return withStream(token,rpc,[]{return 0;});
    }
    template<class Rpc,class StreamBody> int withStream(uint32_t &token,Rpc rpc,StreamBody stream,bool capture=false) {
        if (uncertain()) return -1;
        *this={};
        auto call=[&](Step step) {
            uint8_t packet[GPR_MAX_PACKET]{};
            if (!++token) ++token;
            const uint32_t size=build(packet,sizeof(packet),token,step,capture);
            const uint32_t opcode=step==Speaker || step==Stream ? AR_OP_GRAPH_OPEN :
                step>=CloseStream ? AR_OP_GRAPH_CLOSE : AR_OP_SET_CFG;
            const uint32_t destination=step==Format ? AR_IID_PLAY_SHMEM : AR_APM_IID;
            GprPacket msg{};
            uint32_t result=UINT32_MAX;
            bool sent=false;
            int rc=-1;
            if (size && size<=sizeof(packet) && gpr_decode(packet,size,&msg)==GprOk &&
                msg.size==size && msg.token==token && msg.opcode==opcode &&
                msg.src_domain==GPR_DOMAIN_APPS && msg.dst_domain==GPR_DOMAIN_ADSP &&
                msg.src_port==kGraphPort && msg.dst_port==destination) {
                rc=rpc(packet,size,GraphReply{token,destination,opcode},result,sent);
            }
            if (rc || !sent || result) {
                if (!failed) {failed=step;status=result;}
                if (sent && result==UINT32_MAX) pending=step;
                return rc ? rc : -1;
            }
            confirmed|=1u<<(step-1);
            return 0;
        };
        int rc=call(Speaker);
        if (rc) return rc;
        opened=1;
        rc=call(Interface);
        if (!rc) {
            rc=call(Stream);
            if (!rc) opened|=2;
        }
        if (!rc) rc=call(Convert);
        if (!rc && !capture) rc=call(Format);
        if (!rc) rc=stream();
        // No teardown across an outstanding command. The PCM graph
        // references the device endpoint until its own CLOSE is confirmed.
        if (pending) return rc;
        if (opened&2) {
            const int e=call(CloseStream);
            if (e) return rc ? rc : e;
            closed|=2;
        }
        const int e=call(CloseSpeaker);
        if (!e) closed|=1;
        return rc ? rc : e;
    }
};
} // namespace gaokun::adsp_board
