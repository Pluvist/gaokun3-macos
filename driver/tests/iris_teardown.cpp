// SPDX-License-Identifier: GPL-2.0-only
// Local symbolic packet tags only. The wait, ACK, failure, stop and close paths are extracted.
#include <cassert>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include "IrisQueues.h"
#include "GaokunIrisLive.h"
#include "GaokunVideoPackets.h"
using Session=qcom_iris_session;
enum { HFI_MSG_EVENT_NOTIFY=1,HFI_EVENT_SESSION_ERROR,HFI_EVENT_SYS_ERROR,
       HFI_EVENT_SESSION_SEQUENCE_CHANGED,HFI_MSG_SESSION_EMPTY_BUFFER,HFI_MSG_SESSION_FILL_BUFFER,
       HFI_MSG_SESSION_FLUSH,HFI_MSG_SYS_SESSION_INIT,HFI_MSG_SYS_SESSION_END,
       HFI_MSG_SESSION_LOAD_RESOURCES,HFI_MSG_SESSION_RELEASE_RESOURCES,HFI_MSG_SESSION_START,
       HFI_MSG_SESSION_STOP,HFI_MSG_SESSION_RELEASE_BUFFERS,HFI_FLUSH_ALL,HFI_FLUSH_OUTPUT,
       HFI_CMD_SESSION_FLUSH,HFI_CMD_SESSION_STOP,HFI_CMD_SESSION_RELEASE_RESOURCES,
       HFI_CMD_SYS_SESSION_END,DECODER,QcomIrisCoreError,kIODirectionInOut,
       kMillisecondScale=1,THREAD_UNINT=0 };
enum { HFI_BUFFERFLAG_EOS=1,HFI_BUFFERFLAG_DROP_FRAME=2,HFI_BUFFERFLAG_DATACORRUPT=4,
       HFI_GEN1_PICTURE_IDR=1,HFI_GEN1_PICTURE_I=2 };
struct iris_inst { unsigned id,domain; };
struct hfi_session_pkt { struct { unsigned size, op; } hdr; unsigned id; };
struct hfi_session_flush_pkt { hfi_session_pkt hdr; unsigned type; };
void iris_hfi_gen1_packet_session_cmd(iris_inst *i,hfi_session_pkt *p,unsigned op) {
    *p={{sizeof(*p),op},i->id};
}
struct hfi_msg_session_empty_buffer_done_pkt {
    struct { unsigned size,op,id,error_type; } shdr;
    unsigned offset,len,input_tag,packet_buffer,extra;
};
struct hfi_msg_event_notify_pkt { unsigned w[6]; };
struct hfi_msg_session_flush_done_pkt { unsigned w[5]; };
struct hfi_msg_session_init_done_pkt { unsigned w[4]; };
struct hfi_msg_session_release_buffers_done_pkt { unsigned w[5]; };
// Local FBD layout for testing DPB return decisions, not the firmware ABI.
struct hfi_msg_session_fbd_uncompressed_plane0_pkt {
    unsigned size,op,id,error_type,stream_id,output_tag,packet_buffer;
    unsigned flags,offset,filled_len,time_stamp_hi,time_stamp_lo,picture_type;
};
unsigned requeues,changes;
bool replayChange;
int change(Session *s,const unsigned *,unsigned) {
    assert(replayChange && s->last_error==42);
    ++changes;return -EIO;
}
unsigned notices;
bool replayResize;
int notify(Session *s) {
    assert(replayResize && s->g1.changing && !s->g1.flushing);
    ++notices;return 0;
}
enum Mode { Good, Lost, CoreFault, Rejected, NewFailure, Spurious, Split, LateOnly,
            NakAck, AckNak, AckAck, FaultOnRelease, UnmapFailed, RepeatedError,
            OldOnly, OldThenAll, FlushAckNak, FlushNakAck, ErrorAck, AckError, PeerFlush,
            FaultAfterFlush, FaultAfterEnd, OldRejectThenAll,
            SessionErrorFrame, CorruptFrame, FrameThenNak, NakThenFrame };
Mode mode;
Session a,b;
unsigned waits,sends,released,retained,failures,peerReturns,inFlight,unmaps,completes;
extern "C" int gk_gen1_queue(const gk_gen1_channel *c,const gk_gen1_buffer *p) {
    assert(c->session_id==a.session_id && p->type==QcomIrisBufDpb &&
           p->index==3 && p->address==0x27000000 && p->capacity==4096);
    ++requeues;return 0;
}
struct Memory {
    void complete(unsigned dir) {assert(dir==kIODirectionInOut && unmaps==1); ++completes;}
    void release() {assert(completes==1); ++released;}
} memory,peerMemory;
struct QcomIrisBuffer {Memory *memory; unsigned iova,bytes; } handle;
struct Lease {QcomIrisBuffer buffer; Lease *next;} lease,peerLease;
struct {
    struct { Session *sessions[2]; unsigned state; } api;
    unsigned lock,fault,replies,late,maps,bytes;
    Lease *leases;
} owner{};
namespace runtime {
int unmap(unsigned iova,unsigned bytes) {
    assert(!inFlight && !owner.fault && iova==0x27000000 && bytes==4096);
    ++unmaps;
    return mode==UnmapFailed ? -EIO : 0;
}
}
bool peerOwned() {
    return owner.leases==&peerLease && !peerLease.next && owner.maps==1 && owner.bytes==4096 &&
           peerLease.buffer.memory==&peerMemory && peerLease.buffer.iova==0x28000000;
}
void freeObject(Lease *p) {
    assert(p==&lease);
    if (mode==PeerFlush) assert(peerOwned());
    else assert(!owner.leases && !owner.maps && !owner.bytes);
}
void freeObject(QcomIrisBuffer *p) {
    assert(p==&handle && !p->memory);
    if (mode==PeerFlush) assert(peerOwned());
    else if (owner.leases) {
        assert(owner.fault && owner.leases==&lease && owner.maps==1 && owner.bytes==4096);
        ++retained;
    }
}
#define IOFreeType(ptr,type) freeObject(ptr)
struct Report { unsigned irq; } report;
namespace gen1 {
struct iris_core { unsigned io; qcom_iris_queues q; Report *report; unsigned packet[QCOM_IRIS_CORE_PKT_SIZE/4]; };
}
alignas(4096) unsigned char ring[QCOM_IRIS_QUEUE_BYTES];
gen1::iris_core chip{0,{ring,0x25800000},&report,{}};
unsigned qcom_iris_vpu_clear(unsigned) {return mode==FaultOnRelease && sends==2;}
bool qcom_iris_vpu_watchdog(unsigned intr) {return intr!=0;}
bool online;
uint64_t tick;
uint64_t mach_absolute_time() {return tick;}
void clock_interval_to_deadline(unsigned ms,unsigned scale,uint64_t *end) {
    assert(ms==1000 && scale==1); *end=tick+ms;
}
void IOLockSleepDeadline(unsigned,Session *,uint64_t,unsigned);
#include "replay.inc"

// Mock just the producer. The consumer reads the actual wrapping Gen1 ring.
auto &msgHeader() {return reinterpret_cast<qcom_iris_queue_table *>(ring)->q_hdr[QcomIrisMsgQ];}
void post(std::initializer_list<unsigned> data) {
    auto &h=msgHeader();
    auto *base=ring+sizeof(qcom_iris_queue_table)+QcomIrisMsgQ*QCOM_IRIS_IFACEQ_QUEUE_SIZE;
    assert(*data.begin()==data.size()*4);
    for (unsigned v:data) {
        memcpy(base+4*h.write_idx,&v,4);
        h.write_idx=(h.write_idx+1)%h.q_size;
        assert(h.write_idx!=h.read_idx);
    }
}
void postFrames(unsigned flags,bool peer) {
    post({sizeof(hfi_msg_session_fbd_uncompressed_plane0_pkt),HFI_MSG_SESSION_FILL_BUFFER,
          a.session_id,0,1,2,0x42000000,flags,0,1024,0,321,0});
    if (peer) post({36,HFI_MSG_SESSION_EMPTY_BUFFER,b.session_id,0,0,0,2,0x40000000,0});
    post({36,HFI_MSG_SESSION_EMPTY_BUFFER,a.session_id,0,0,0,2,0x41000000,0});
}
void IOLockSleepDeadline(unsigned,Session *s,uint64_t until,unsigned) {
    if (mode==PeerFlush && s==&b) {
        assert(until==1000 && inFlight==HFI_MSG_SESSION_FLUSH && b.g1.expected==inFlight);
        post({20,inFlight,b.session_id,0,HFI_FLUSH_ALL});
        assert(drainMessages(chip) && b.responded && !a.responded && a.g1.flushing);
        assert(!unmaps && owner.maps==2 && peerLease.next==&lease);
        tick=999;return;
    }
    assert(s==&a && inFlight && inFlight==s->g1.expected && ++waits<=1001);
    if (mode==FrameThenNak || mode==NakThenFrame) {
        assert(waits==1 && inFlight==HFI_MSG_SESSION_FLUSH && s->g1.sent_flush==HFI_FLUSH_ALL);
        if (mode==FrameThenNak) postFrames(HFI_BUFFERFLAG_EOS,true);
        post({20,inFlight,s->session_id,17,HFI_FLUSH_ALL});
        if (mode==NakThenFrame) postFrames(HFI_BUFFERFLAG_EOS,true);
        assert(drainMessages(chip) && s->responded && !owner.fault && !unmaps);
        inFlight=0;return;
    }
    if (mode==PeerFlush && waits==1) {
        assert(until==1000 && !flush(&b,HFI_FLUSH_ALL,false));
        assert(!b.g1.expected && !b.g1.flushing && !s->responded && !unmaps);
        return;
    }
    if ((mode==OldOnly || mode==OldThenAll || mode==OldRejectThenAll) && waits==1) {
        assert(until==1000 && s->g1.sent_flush==HFI_FLUSH_ALL);
        post({20,HFI_MSG_SESSION_FLUSH,s->session_id,mode==OldRejectThenAll ? 17u : 0u,HFI_FLUSH_OUTPUT});
        assert(drainMessages(chip) && !s->responded && s->g1.flushing && !unmaps);
        tick=until-1;return;
    }
    if (mode==OldOnly && waits==2) {
        assert(until==1000 && tick==999 && !unmaps && !s->responded);
        tick=until;return;
    }
    if ((mode==OldThenAll || mode==OldRejectThenAll || mode==PeerFlush) && waits==2) assert(until==1000);
    if (mode==Lost) {tick=until;return;}
    if (mode==CoreFault) {
        post({24,HFI_MSG_EVENT_NOTIFY,s->session_id,HFI_EVENT_SYS_ERROR,99,0});
        assert(!drainMessages(chip));return;
    }
    if (mode==NewFailure) {qcom_iris_session_fail(s,88);return;}
    if (mode==Spurious && waits==1) {tick+=999;return;}
    if (mode==RepeatedError) {
        assert(until==1000);
        post({24,HFI_MSG_EVENT_NOTIFY,s->session_id,HFI_EVENT_SESSION_ERROR,43,0});
        assert(drainMessages(chip) && !s->responded && !unmaps);
        ++tick;return;
    }
    if (mode==Split && waits==1) {
        for (unsigned j=0;j<253;++j) post({16,HFI_MSG_SESSION_STOP,10+j,0});
        post({24,HFI_MSG_EVENT_NOTIFY,s->session_id,HFI_EVENT_SESSION_ERROR,43,0});
        post({16,HFI_MSG_SESSION_START,s->session_id,0});
        post({36,HFI_MSG_SESSION_EMPTY_BUFFER,b.session_id,0,0,0,2,0x40000000,0});
        post({16,inFlight,s->session_id,0});
        assert(!drainMessages(chip) && pending(chip) && owner.replies==256 &&
               !s->responded && peerReturns==1 && !unmaps && owner.late==253);
        tick+=999;return;
    }
    if (mode==LateOnly) {
        post({16,inFlight,77,0});
        post({16,HFI_MSG_SYS_SESSION_END,s->session_id,0});
        assert(drainMessages(chip) && !s->responded);
        tick=until;return;
    }
    if (!peerReturns) post({36,HFI_MSG_SESSION_EMPTY_BUFFER,b.session_id,0,0,0,2,0x40000000,0});
    if (mode==FaultOnRelease && sends==2) {
        assert(!drainMessages(chip));return;
    }
    // A core error can arrive after a matching success but before the waiter runs.
    if ((mode==FaultAfterFlush && inFlight==HFI_MSG_SESSION_FLUSH) ||
        (mode==FaultAfterEnd && inFlight==HFI_MSG_SYS_SESSION_END)) {
        post({20,inFlight,s->session_id,0,s->g1.sent_flush});
        post({24,HFI_MSG_EVENT_NOTIFY,b.session_id,HFI_EVENT_SYS_ERROR,99,0});
        assert(!drainMessages(chip) && owner.fault==99 && !pending(chip) && !unmaps);
        inFlight=0;return;
    }
    if (!(mode==Split && waits==2)) {
        if (mode==FlushNakAck && waits==1) post({20,inFlight,s->session_id,17,s->g1.sent_flush});
        if (mode==ErrorAck && waits==1)
            post({24,HFI_MSG_EVENT_NOTIFY,s->session_id,HFI_EVENT_SESSION_ERROR,77,0});
        if (mode==NakAck && sends==1) post({16,inFlight,s->session_id,17});
        post({20,inFlight,s->session_id,mode==Rejected ? 17u : 0u,s->g1.sent_flush});
        if (mode==AckError && waits==1)
            post({24,HFI_MSG_EVENT_NOTIFY,s->session_id,HFI_EVENT_SESSION_ERROR,77,0});
        if (mode==FlushAckNak && waits==1) post({20,inFlight,s->session_id,17,s->g1.sent_flush});
        if (mode==AckNak && sends==1) post({16,inFlight,s->session_id,17});
        if (mode==AckAck && sends==1) post({16,inFlight,s->session_id,0});
    }
    assert(drainMessages(chip) && !pending(chip) && s->responded);
    inFlight=0;
}
int sendCmd(void *,const void *bytes,unsigned size) {
    const auto *p=static_cast<const unsigned *>(bytes);
    if (mode==PeerFlush && p[2]==b.session_id) {
        assert(!owner.fault && size==16 && p[0]==size && p[1]==HFI_CMD_SESSION_FLUSH &&
               p[3]==HFI_FLUSH_ALL && a.g1.expected==inFlight && !a.responded);
        return 0;
    }
    assert(!owner.fault && !inFlight && p[0]==size && p[2]==a.session_id);
    ++sends;
    switch(p[1]) {
    case HFI_CMD_SESSION_FLUSH:inFlight=HFI_MSG_SESSION_FLUSH;break;
    case HFI_CMD_SESSION_STOP:inFlight=HFI_MSG_SESSION_STOP;break;
    case HFI_CMD_SESSION_RELEASE_RESOURCES:inFlight=HFI_MSG_SESSION_RELEASE_RESOURCES;break;
    case HFI_CMD_SYS_SESSION_END:inFlight=HFI_MSG_SYS_SESSION_END;break;
    default:assert(false);
    }
    return 0;
}
void setup(Mode m,bool failed=true) {
    mode=m; tick=0; waits=sends=released=retained=peerReturns=inFlight=0;
    owner={}; online=true; a={}; b={};
    unmaps=completes=notices=requeues=changes=0;
    qcom_iris_queues_init(&chip.q,nullptr);
    msgHeader().read_idx=msgHeader().write_idx=msgHeader().q_size-2;
    static const auto ops=[] {
        qcom_iris_session_ops o{};
        o.send=sendCmd;o.wait=opWait;o.signal=[](void *,Session *){};
        o.allocate=[](void *,unsigned,uint64_t *,void **){return -1;};
        o.release=opRelease;
        o.input_done=[](void *,Session *s,const qcom_iris_frame *f){
            assert(s==&b && f->index==2 && f->timestamp==123 && !f->error); ++peerReturns;};
        return o;
    }();
    a.ops=&ops;a.session_id=1;a.num_vpp_pipe=4;a.codec=QcomIrisCodecH264;
    a.state=QcomIrisStreaming;a.g1.streaming=a.g1.loaded=true;b=a;b.session_id=2;
    handle={&memory,0x27000000,4096};lease={handle,nullptr};
    owner.leases=&lease;owner.maps=1;owner.bytes=4096;
    a.internal[0].handle=&handle;a.internal[0].type=QcomIrisBufDpb;
    b.g1.input[2]={0x40000000,4096,123};owner.api.sessions[0]=&a;owner.api.sessions[1]=&b;
    if (failed) {
        unsigned event[]={24,HFI_MSG_EVENT_NOTIFY,a.session_id,HFI_EVENT_SESSION_ERROR,42,0};
        assert(gk_iris_reply(&a,event,sizeof event)==-EIO && a.state==QcomIrisError);
        assert(!owner.fault && b.state==QcomIrisStreaming);
    }
}
void check(const char *name,int rc,bool ok) {
    printf("%s %s rc=%d sent=%u waits=%u ms=%llu fault=%u online=%d peerEBD=%u released=%u retained=%u replies=%u unmaps=%u\n",
           ok?"PASS":"FAIL",name,rc,sends,waits,(unsigned long long)tick,owner.fault,online,peerReturns,released,retained,owner.replies,unmaps);
    if(!ok) ++failures;
}
bool healthy() {
    return online && !owner.fault && b.state==QcomIrisStreaming && peerReturns==1 &&
           !b.g1.input[2].iova && released==1 && !retained && !inFlight && unmaps==1 &&
           !owner.maps && !owner.bytes && !owner.leases && !pending(chip);
}
// Start a real asynchronous resize FLUSH, then deliver the reply before streamOff.
void resizeReply(unsigned error,bool failFirst) {
    a.g1.changing=true;
    a.sub_state|=QcomIrisSubDrc;
    assert(!flush(&a,HFI_FLUSH_OUTPUT,true) && !a.g1.expected && a.g1.flushing);
    if (failFirst) post({24,HFI_MSG_EVENT_NOTIFY,a.session_id,HFI_EVENT_SESSION_ERROR,42,0});
    post({20,HFI_MSG_SESSION_FLUSH,a.session_id,error,HFI_FLUSH_OUTPUT});
    replayResize=true;
    assert(drainMessages(chip) && !a.g1.flushing && !unmaps);
    replayResize=false;
    inFlight=0;
}
bool pinned() {
    return !online && owner.fault && !unmaps && !released && !completes &&
           owner.leases==&lease && owner.maps==1 && owner.bytes==4096 &&
           lease.buffer.memory==&memory && a.internal[0].handle==&handle;
}
// Return owned slots after a failure without reporting a picture or EOS.
// The other session's input at the same index must complete normally.
void frameBatch(Mode m) {
    setup(m,false);
    struct Returns {
        unsigned inputs,outputs,errors;
        qcom_iris_frame input,output;
    } frames{};
    auto ops=*a.ops;
    ops.context=&frames;
    ops.failed=[](void *ctx,Session *s,unsigned) {
        assert(s==&a); ++static_cast<Returns *>(ctx)->errors;
    };
    ops.input_done=[](void *ctx,Session *s,const qcom_iris_frame *f) {
        assert(s==&a && f->index==2 && f->timestamp==321 && f->device_addr==0x41000000);
        auto &r=*static_cast<Returns *>(ctx); ++r.inputs; r.input=*f;
    };
    ops.output_done=[](void *ctx,Session *s,const qcom_iris_frame *f) {
        assert(s==&a && f->index==2 && f->timestamp==321 && f->device_addr==0x42000000);
        auto &r=*static_cast<Returns *>(ctx); ++r.outputs; r.output=*f;
    };
    const auto *original=a.ops;
    a.ops=&ops;
    a.g1.input[2]={0x41000000,4096,321};
    a.g1.output[2]={0x42000000,4096,0};
    a.sub_state=QcomIrisSubDrain;
    const bool nak=m==FrameThenNak || m==NakThenFrame;
    const bool bad=m==SessionErrorFrame || m==CorruptFrame || m==NakThenFrame;
    int rc=0;
    if (nak) {
        rc=qcom_iris_session_stop(&a,false);
    } else {
        if (m==SessionErrorFrame) post({24,HFI_MSG_EVENT_NOTIFY,a.session_id,HFI_EVENT_SESSION_ERROR,42,0});
        const unsigned flags=HFI_BUFFERFLAG_EOS | (m==CorruptFrame ? HFI_BUFFERFLAG_DATACORRUPT : 0u);
        postFrames(flags,true);
        if (bad) postFrames(flags,false); // no second completion for the same slots
        assert(drainMessages(chip));
    }
    assert(!pending(chip) && !a.g1.input[2].iova && !a.g1.output[2].iova && peerReturns==1);
    const bool ok=frames.inputs==1 && frames.outputs==1 && frames.errors==unsigned(bad || nak) &&
        frames.input.error==bad && frames.output.error==bad && frames.output.last==!bad &&
        frames.output.data_size==(bad ? 0u : 1024u) && (m!=SessionErrorFrame || a.last_error==42) &&
        a.sub_state==(bad ? QcomIrisSubDrain :
            (QcomIrisSubDrain|QcomIrisSubDrainLast|QcomIrisSubOutputPause));
    if (nak) {
        check(m==FrameThenNak?"frame-then-nak":"nak-then-frame",rc,
              ok && rc && a.last_error==17 && pinned() && waits==1 && sends==1);
    } else {
        rc=qcom_iris_session_close(&a);
        check(m==SessionErrorFrame?"session-error-then-eos":m==CorruptFrame?"corrupt-eos":"healthy-eos",rc,
              ok && !rc && healthy() && waits==3 && sends==3 && !a.internal[0].handle);
    }
    a.ops=original;
}
int main() {
    for (Mode m:{Good,SessionErrorFrame,CorruptFrame,FrameThenNak,NakThenFrame}) frameBatch(m);
    setup(Good,false);
    int rc=qcom_iris_session_close(&a);
    check("normal-close",rc,!rc && healthy() && waits==3);
    setup(Good);
    rc=qcom_iris_session_close(&a);
    check("failed-close",rc,!rc && healthy() && waits==3);
    setup(Good);
    rc=qcom_iris_session_stop(&a,true);
    if(!rc) rc=qcom_iris_session_close(&a);
    check("failed-streamoff",rc,!rc && healthy() && waits==4);
    setup(Spurious);
    rc=qcom_iris_session_close(&a);
    check("spurious-999ms",rc,!rc && healthy() && waits==4 && tick==999);
    setup(Lost);
    rc=qcom_iris_session_close(&a);
    check("lost-ack",rc,rc && !online && owner.fault && waits==1 && tick==1000 && !released && retained==1);
    setup(CoreFault);
    rc=qcom_iris_session_close(&a);
    check("core-fault",rc,rc && !online && owner.fault==99 && waits==1 && !released && retained==1);
    setup(Rejected);
    rc=qcom_iris_session_close(&a);
    check("rejected-ack",rc,rc && !online && owner.fault && waits==1 && !released && retained==1);
    setup(NewFailure,false);
    rc=qcom_iris_session_close(&a);
    check("new-error-in-wait",rc,rc && !online && owner.fault && waits==1 && !released && retained==1);
    setup(Good);
    a.g1.changing=a.g1.flushing=true;
    a.g1.sent_flush=HFI_FLUSH_OUTPUT;
    inFlight=HFI_MSG_SESSION_FLUSH;
    rc=qcom_iris_session_close(&a);
    check("failed-pending-drc",rc,!rc && healthy() && waits==4 && sends==3);
    setup(Good);
    a.g1.expected=HFI_MSG_SESSION_START;
    bool answered=QcomIrisDeviceWait(&a,1000);
    check("failed-start-no-retry",answered,!answered && !waits && !tick && !owner.fault);
    setup(Good);
    a.g1.expected=HFI_MSG_SESSION_RELEASE_BUFFERS;
    answered=QcomIrisDeviceWait(&a,1000);
    check("failed-rebind-no-retry",answered,!answered && !waits && !tick && !owner.fault);
    setup(Split);
    rc=qcom_iris_session_close(&a);
    check("wrap-ack-257",rc,!rc && healthy() && waits==4 && tick==999 && owner.replies==259);
    setup(LateOnly);
    rc=qcom_iris_session_close(&a);
    check("wrong-session-and-type",rc,rc && !online && tick==1000 && owner.late==1 && !unmaps && retained==1);
    setup(RepeatedError);
    rc=qcom_iris_session_close(&a);
    check("1000-repeated-errors",rc,rc && tick==1000 && waits==1000 && !online && !unmaps && retained==1);
    setup(FaultOnRelease);
    rc=qcom_iris_session_close(&a);
    check("watchdog-after-stop",rc,rc && owner.fault==0x30001 && sends==2 && !unmaps && retained==1);
    for (Mode m:{NakAck,AckNak}) {
        setup(m);
        rc=qcom_iris_session_close(&a);
        check(m==NakAck?"reject-then-success":"success-then-reject",rc,
              rc && !online && sends==1 && waits==1 && a.g1.ack_error==17 && !unmaps && retained==1);
    }
    setup(NakAck,false);
    rc=qcom_iris_session_close(&a);
    check("normal-reject-then-success",rc,rc && !online && sends==1 && waits==1 &&
          a.g1.ack_error==17 && !unmaps && retained==1);
    setup(AckAck,false);
    a.g1.ack_error=23;a.responded=true;
    rc=qcom_iris_session_close(&a);
    check("old-error-reset-two-success",rc,!rc && healthy() && sends==3 && waits==3 &&
          owner.replies==5 && !a.g1.ack_error);
    setup(UnmapFailed);
    rc=qcom_iris_session_close(&a);
    check("unmap-failed",rc,rc && !online && owner.fault==0x30006 && unmaps==1 && !released && retained==1);
    for (Mode m:{FlushAckNak,FlushNakAck}) {
        setup(m);
        rc=qcom_iris_session_stop(&a,false);
        check(m==FlushAckNak?"flush-success-reject":"flush-reject-success",rc,
              rc && a.g1.ack_error==17 && pinned() && waits==1 && sends==1 && peerReturns==1);
    }
    for (Mode m:{ErrorAck,AckError}) {
        setup(m,false);
        rc=qcom_iris_session_stop(&a,false);
        check(m==ErrorAck?"new-error-then-flush":"flush-then-new-error",rc,
              rc && a.state==QcomIrisError && a.last_error==77 && pinned() && waits==1 && sends==1);
    }
    setup(Good,false);
    resizeReply(0,false);
    rc=qcom_iris_session_stop(&a,false);
    check("resize-before-stop",rc,!rc && notices==1 && !waits && sends==1 && unmaps==1 && released==1);
    setup(OldThenAll,false);
    resizeReply(0,false);
    rc=qcom_iris_session_stop(&a,true);
    check("completed-resize-old-then-all",rc,!rc && healthy() && notices==1 &&
          sends==4 && waits==4 && tick==999 && a.state==QcomIrisInit);
    setup(OldOnly,false);
    resizeReply(0,false);
    rc=qcom_iris_session_stop(&a,true);
    check("completed-resize-old-only",rc,rc && pinned() && notices==1 &&
          sends==2 && waits==2 && tick==1000);
    setup(Lost,false);
    resizeReply(0,false);
    post({20,HFI_MSG_SESSION_FLUSH,a.session_id,17,HFI_FLUSH_OUTPUT});
    assert(drainMessages(chip));
    rc=qcom_iris_session_stop(&a,false);
    check("completed-resize-late-reject",rc,rc && pinned() && notices==1 &&
          sends==2 && waits==1 && tick==1000 && !(a.sub_state&QcomIrisSubDrcLast));
    setup(Good,false);
    resizeReply(0,true);
    rc=qcom_iris_session_close(&a);
    check("resize-after-error",rc,!rc && !notices && a.last_error==42 && healthy() && sends==4 && waits==3);
    for (Mode m:{OldOnly,OldThenAll}) {
        setup(m,false);
        resizeReply(17,false);
        rc=qcom_iris_session_stop(&a,false);
        if (m==OldOnly) {
            check("rejected-resize-old-only",rc,rc && pinned() && !notices && sends==2 &&
                  tick==1000 && waits==2 && !(a.sub_state&QcomIrisSubDrcLast));
        } else {
            check("rejected-resize-old-then-all",rc,!rc && healthy() && !notices &&
                  sends==2 && waits==2 && tick==999 && !(a.sub_state&QcomIrisSubDrcLast));
        }
    }
    setup(PeerFlush);
    peerLease={{&peerMemory,0x28000000,4096},&lease};
    owner.leases=&peerLease;owner.maps=2;owner.bytes=8192;
    rc=qcom_iris_session_stop(&a,false);
    check("peer-flush-same-op",rc,!rc && !owner.fault && online && peerOwned() && sends==1 &&
          waits==2 && tick==999 && unmaps==1 && released==1 && peerReturns==1 &&
          b.state==QcomIrisStreaming && !b.g1.input[2].iova && owner.replies==3 && !pending(chip));
    setup(OldRejectThenAll,false);
    resizeReply(0,true);
    rc=qcom_iris_session_stop(&a,true);
    check("failed-resize-late-reject-then-all",rc,!rc && healthy() && !notices &&
          sends==4 && waits==4 && tick==999 && a.last_error==42);
    setup(FaultAfterFlush);
    rc=qcom_iris_session_stop(&a,false);
    check("flush-ack-then-peer-core-fault",rc,rc && pinned() && owner.fault==99 &&
          waits==1 && sends==1 && peerReturns==1 && a.last_error==42 && b.last_error==99);
    setup(FaultAfterEnd);
    rc=qcom_iris_session_close(&a);
    check("end-ack-then-peer-core-fault",rc,rc && !online && owner.fault==99 &&
          waits==3 && sends==3 && !unmaps && !released && retained==1 &&
          a.last_error==42 && b.last_error==99 && owner.leases==&lease);
    for (bool input:{false,true}) {
        setup(UnmapFailed);
        rc=qcom_iris_session_stop(&a,input);
        check(input?"input-unmap-error":"output-unmap-error",rc,rc && !online &&
              owner.fault==0x30006 && unmaps==1 && !released && retained==1 &&
              a.state==QcomIrisError && a.last_error==42 && !a.internal[0].handle);
    }
    for (bool error:{false,true}) {
        setup(Good,false);
        auto &dpb=a.internal[0];
        dpb.queued=true;dpb.index=3;dpb.device_addr=0x27000000;dpb.size=4096;
        if (error) post({24,HFI_MSG_EVENT_NOTIFY,a.session_id,HFI_EVENT_SESSION_ERROR,42,0});
        post({sizeof(hfi_msg_session_fbd_uncompressed_plane0_pkt),HFI_MSG_SESSION_FILL_BUFFER,
              a.session_id,0,0,3,0x27000000,0,0,0,0,0,0});
        post({36,HFI_MSG_SESSION_EMPTY_BUFFER,b.session_id,0,0,0,2,0x40000000,0});
        assert(drainMessages(chip) && peerReturns==1 && !unmaps && owner.leases==&lease);
        const bool queued=dpb.queued;
        rc=qcom_iris_session_close(&a);
        check(error?"dpb-after-error":"dpb-before-error",rc,!rc && healthy() &&
              requeues==unsigned(!error) && queued==!error && waits==3 && sends==3);
    }
    setup(Good);
    replayChange=true;
    post({24,HFI_MSG_EVENT_NOTIFY,a.session_id,HFI_EVENT_SESSION_SEQUENCE_CHANGED,0,0});
    assert(drainMessages(chip));
    replayChange=false;
    rc=qcom_iris_session_close(&a);
    check("sequence-change-after-error",rc,!rc && healthy() && !changes && a.last_error==42);
    // A successful streamOff after an error is cleanup, not a restart. Keep
    // dispatching replies until close, but never accept a new format change.
    for (bool input:{false,true}) {
        setup(Good);
        rc=qcom_iris_session_stop(&a,input);
        const bool failed=a.state==QcomIrisError;
        replayChange=true;
        post({24,HFI_MSG_EVENT_NOTIFY,a.session_id,HFI_EVENT_SESSION_SEQUENCE_CHANGED,0,0});
        assert(drainMessages(chip));
        replayChange=false;
        if (!rc) rc=qcom_iris_session_close(&a);
        check(input?"failed-input-stop-late-sequence":"failed-output-stop-late-sequence",
              rc,!rc && failed && !changes && a.last_error==42 && healthy() && sends==4 && waits==4);
    }
    return failures?1:0;
}
