// SPDX-License-Identifier: GPL-2.0-only
// Run with python3 -B tests/video_tune_session.py after make fetch.
#include "GaokunIrisLive.h"
#include "iris_hfi_gen1_defines.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>

static unsigned quarantined;
extern "C" void gk_iris_quarantine(qcom_iris_session *,uint32_t) { ++quarantined; }

namespace {
constexpr uint32_t reference=0x26000000, capture=0x27000000;
struct Host {
    qcom_iris_session s{};
    qcom_iris_session_ops ops{};
    unsigned queued=0,freed=0,pictures=0;
    uint32_t inject=0,timeout=0;
    bool beforeAck=false;

    Host() {
        ops.context=this;
        ops.send=[](void *p,const void *packet,uint32_t) {
            if (static_cast<const uint32_t *>(packet)[1]==HFI_CMD_SESSION_FILL_BUFFER)
                ++static_cast<Host *>(p)->queued;
            return 0;
        };
        ops.allocate=[](void *,uint32_t,uint64_t *,void **) {return -1;};
        ops.release=[](void *p,void *handle) {
            assert(p==handle);
            ++static_cast<Host *>(p)->freed;
        };
        ops.output_done=[](void *p,qcom_iris_session *,const qcom_iris_frame *) {
            ++static_cast<Host *>(p)->pictures;
        };
        ops.signal=[](void *,qcom_iris_session *) {};
        ops.wait=[](void *p,qcom_iris_session *session,unsigned) {
            auto &h=*static_cast<Host *>(p);
            const uint32_t id=session->g1.expected;
            if (id==h.timeout) return false;
            if (id==HFI_MSG_SESSION_FLUSH && h.beforeAck)
                assert(!h.done(1,capture) && h.pictures==1);
            uint32_t ack[]={20,id,session->session_id,0,session->g1.sent_flush};
            assert(!gk_iris_reply(session,ack,sizeof(ack)) && session->responded);
            // pump() can drain more packets under the lock before waitAck resumes.
            if (id==h.inject) {
                assert(!h.done(0,reference));
                assert(!h.queued && !session->internal[0].queued);
                assert(!h.done(0,reference)); // duplicate return
                assert(!h.done(1,capture,HFI_BUFFERFLAG_EOS));
                assert(!session->g1.output[0].iova && !h.pictures && !(session->sub_state&QcomIrisSubDrainLast));
            }
            return true;
        };
        qcom_iris_session_init(&s,&ops,nullptr,nullptr,17,false,QcomIrisCodecH264,4);
        s.state=QcomIrisStreaming;
        s.g1.loaded=s.g1.streaming=s.g1.configured=true;
        s.internal[0]={QcomIrisBufDpb,0,65536,reference,this,true,false};
        s.g1.output[0]={capture,65536,0};
    }

    int done(uint32_t stream,uint32_t address,uint32_t flags=0) {
        hfi_msg_session_fbd_uncompressed_plane0_pkt b{};
        b.shdr.hdr.size=sizeof(b);
        b.shdr.hdr.pkt_type=HFI_MSG_SESSION_FILL_BUFFER;
        b.shdr.session_id=s.session_id;
        b.stream_id=stream;
        b.flags=flags;
        b.packet_buffer=address;
        b.filled_len=1024;
        return gk_iris_reply(&s,&b,sizeof(b));
    }
};
}

int main() {
    for (uint32_t ack : {HFI_MSG_SESSION_FLUSH,HFI_MSG_SESSION_STOP}) {
        Host h;
        h.inject=ack;
        assert(!qcom_iris_session_stop(&h.s,ack==HFI_MSG_SESSION_STOP));
        assert(h.freed==1 && !h.queued);
        assert(!h.done(0,reference) && !h.done(1,capture));
        assert(!h.pictures && h.s.state!=QcomIrisError);
        assert(!qcom_iris_session_close(&h.s) && h.freed==1 && !quarantined);
    }
    Host inFlight;
    inFlight.beforeAck=true;
    assert(!qcom_iris_session_stop(&inFlight.s,false) && inFlight.pictures==1);
    assert(!qcom_iris_session_close(&inFlight.s) && !quarantined);
    Host closing;
    closing.inject=HFI_MSG_SESSION_STOP; // direct close has no preceding FLUSH_ALL
    assert(!qcom_iris_session_close(&closing.s) && closing.freed==1 && !quarantined);
    // A resize flush completes asynchronously, without a sleeping waiter.
    Host resize;
    auto &s=resize.s;
    uint32_t change[]={0,HFI_MSG_EVENT_NOTIFY,s.session_id,HFI_EVENT_SESSION_SEQUENCE_CHANGED,
        HFI_EVENT_DATA_SEQUENCE_CHANGED_INSUFFICIENT_BUF_RESOURCES,3,
        HFI_PROPERTY_PARAM_FRAME_SIZE,1,640,256,HFI_PROPERTY_PARAM_VDEC_DPB_COUNTS,8,8,8,0,5,
        HFI_PROPERTY_PARAM_VDEC_PIC_STRUCT,1};
    change[0]=sizeof(change);
    assert(!gk_iris_reply(&s,change,sizeof(change)) && s.g1.flushing);
    uint32_t flush[]={20,HFI_MSG_SESSION_FLUSH,s.session_id,0,HFI_FLUSH_OUTPUT};
    assert(!gk_iris_reply(&s,flush,sizeof(flush)) && (s.sub_state&QcomIrisSubDrcLast));
    assert(!resize.done(0,reference) && !resize.done(0,reference) && !resize.queued);
    assert(!resize.done(1,capture,HFI_BUFFERFLAG_EOS) && !resize.pictures);
    assert(!(s.sub_state&QcomIrisSubDrainLast));
    assert(!qcom_iris_session_stop(&s,false) && resize.freed==1);
    assert(!resize.done(1,capture) && !resize.pictures && !s.g1.seeking);
    assert(!qcom_iris_session_close(&s) && !quarantined);
    Host live;
    assert(!live.done(0,reference) && live.queued==1 && live.s.internal[0].queued);
    assert(!live.done(1,capture) && live.pictures==1);
    assert(live.done(1,capture) && live.s.state==QcomIrisError);
    Host bad;
    assert(bad.done(0,reference+4096) && bad.s.state==QcomIrisError && !bad.queued);
    Host corrupt;
    corrupt.s.sub_state=QcomIrisSubDrc|QcomIrisSubDrcLast;
    assert(corrupt.done(1,capture,HFI_BUFFERFLAG_DATACORRUPT));
    assert(corrupt.s.state==QcomIrisError && !corrupt.pictures);
    for (uint32_t ack : {HFI_MSG_SESSION_FLUSH,HFI_MSG_SESSION_STOP}) {
        Host lost;
        const auto prior=quarantined;
        lost.timeout=ack;
        assert(qcom_iris_session_stop(&lost.s,ack==HFI_MSG_SESSION_STOP));
        assert(quarantined>prior && lost.s.state==QcomIrisError);
        assert(!lost.freed && !lost.queued && lost.s.internal[0].handle);
    }
    puts("PASS Gen1 late DPB, capture and EOS, active frame matching and stop/flush timeouts");
}
