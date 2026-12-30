// SPDX-License-Identifier: GPL-2.0-only
// Adapt the decoder part of gaokun3/linux iris_vdec.c and
// iris_hfi_gen1_response.c. QcomIris owns the ring and size calculator.
#pragma once
#include <string.h>
#include <stddef.h>
#include "GaokunVideoHfi.h"
#include "GaokunVideoPackets.h"

namespace gaokun::video::gen1 {
struct Clip {
    const uint8_t *bytes;
    uint32_t length;
    const uint8_t *reference;
    const uint32_t *lengths=nullptr;
    unsigned count=1;
};
using PictureCheck = bool (*)(const uint8_t *, uint32_t, const uint8_t *, uint32_t &);

// Bounded parser for the variable-length Gen1 source-change property list.
struct StreamFields {
    uint32_t left=0, top=0, width=0, height=0;
    uint32_t profile=0, level=0, color=0, progressive=0;
};
inline int sourceChange(DecodeReport &d, const uint32_t *p, size_t bytes,StreamFields *fields=nullptr) {
    if (bytes<sizeof(hfi_msg_event_notify_pkt) || (bytes&3) ||
        (p[4]!=HFI_EVENT_DATA_SEQUENCE_CHANGED_SUFFICIENT_BUF_RESOURCES &&
         p[4]!=HFI_EVENT_DATA_SEQUENCE_CHANGED_INSUFFICIENT_BUF_RESOURCES) ||
        !p[5] || p[5]>32) return -231;
    size_t at=sizeof(hfi_msg_event_notify_pkt)/4, words=bytes/4;
    for (uint32_t i=0;i<p[5];++i) {
        if (at>=words) return -232;
        d.property=p[at++];
        const auto *data=p+at;
        size_t n=0;
        switch (d.property) {
        case HFI_PROPERTY_PARAM_FRAME_SIZE: n=sizeof(hfi_framesize); break;
        case HFI_PROPERTY_PARAM_PROFILE_LEVEL_CURRENT: n=sizeof(hfi_profile_level); break;
        case HFI_PROPERTY_PARAM_VDEC_PIXEL_BITDEPTH: n=sizeof(hfi_bit_depth); break;
        case HFI_PROPERTY_PARAM_VDEC_PIC_STRUCT: n=sizeof(hfi_pic_struct); break;
        case HFI_PROPERTY_PARAM_VDEC_COLOUR_SPACE: n=sizeof(hfi_colour_space); break;
        case HFI_PROPERTY_CONFIG_VDEC_ENTROPY: n=4; break;
        case HFI_PROPERTY_CONFIG_BUFFER_REQUIREMENTS: n=sizeof(hfi_buffer_requirements); break;
        case HFI_INDEX_EXTRADATA_INPUT_CROP: n=sizeof(hfi_extradata_input_crop); break;
        case HFI_PROPERTY_PARAM_VDEC_DPB_COUNTS: n=sizeof(hfi_dpb_counts); break;
        default: return -233;
        }
        if (n>(words-at)*4) return -232;
        switch (d.property) {
        case HFI_PROPERTY_PARAM_FRAME_SIZE: {
            hfi_framesize f{};
            memcpy(&f,data,sizeof(f));
            d.width=f.width; d.height=f.height; break;
        }
        case HFI_PROPERTY_PARAM_VDEC_PIXEL_BITDEPTH: d.bitDepth=data[1]; break;
        case HFI_PROPERTY_CONFIG_BUFFER_REQUIREMENTS:
            d.fwMin=data[offsetof(hfi_buffer_requirements,count_min)/4]; break;
        case HFI_PROPERTY_PARAM_VDEC_DPB_COUNTS:
            d.fwMin=data[offsetof(hfi_dpb_counts,fw_min_count)/4]; break;
        default: break;
        }
        if (fields) {
            switch (d.property) {
            case HFI_PROPERTY_PARAM_PROFILE_LEVEL_CURRENT:
                fields->profile=data[0];fields->level=data[1];break;
            case HFI_PROPERTY_PARAM_VDEC_PIC_STRUCT: fields->progressive=data[0];break;
            case HFI_PROPERTY_PARAM_VDEC_COLOUR_SPACE: fields->color=data[0];break;
            case HFI_INDEX_EXTRADATA_INPUT_CROP: {
                hfi_extradata_input_crop crop{};
                memcpy(&crop,data,sizeof(crop));
                fields->left=crop.left; fields->top=crop.top;
                fields->width=crop.width; fields->height=crop.height;
                break;
            }
            default: break;
            }
        }
        at+=n/4;
    }
    if (d.width<128 || d.height<128 || d.width>4096 || d.height>4096 || d.fwMin>32 ||
        (d.bitDepth!=HFI_BITDEPTH_8 && d.bitDepth!=HFI_BITDEPTH_10)) return -234;
    ++d.changes;
    return 0;
}

struct Decoder {
    static constexpr unsigned firstSid=3, kMax=32;
    static constexpr uint64_t timestamp=41000;
    iris_core &core;
    FrameArena &memory;
    const Clip &clip;
    PictureCheck check;
    BootReport &r;
    DecodeReport &d;
    uint32_t sid=firstSid;
    iris_inst inst{sid,DECODER};
    qcom_iris_buffer_query fmt{};
    gk_gen1_channel channel{this,write,sid};
    static constexpr uint64_t interval=41667;
    gk_gen1_buffer inputs[4]{}, dpbs[kMax]{}, outputs[kMax]{};
    uint32_t returned=0, displayed=0, awaitingRelease=0;
    uint32_t dpbCount=0, outCount=0;
    static int write(void *ctx,const void *packet, uint32_t length) {
        auto &s=*static_cast<Decoder *>(ctx);
        if (length<12 || (length&3)) return -235;
        return iris_hfi_queue_cmd_write_locked(&s.core,packet,length);
    }
    int command(uint32_t cmd, uint32_t reply=0) {
        hfi_session_pkt pkt{};
        iris_hfi_gen1_packet_session_cmd(&inst,&pkt,cmd);
        const int rc=write(this,&pkt,sizeof(pkt));
        if (rc || !reply) return rc;
        return receiveUntil(reply);
    }
    static constexpr unsigned kInterruptLimit=256;
    static constexpr unsigned kFrameDone=0xff000001;
    int receiveUntil(uint32_t expected) {
        auto *p=core.packet;
        for (unsigned i=0; i<kInterruptLimit; ++i) {
            if (const int rc=waitMessage(core)) return rc;
            if (const int rc=inspectDebug(core,8)) return rc;
            const int n=qcom_iris_queue_read(&core.q,QcomIrisMsgQ,p,sizeof(core.packet));
            if (!n) continue;
            if (n<12 || uint32_t(n)!=p[0] || (n&3)) return -164;
            ++r.replies;
            d.last=r.msg=p[1];
            if (p[1]==HFI_MSG_EVENT_NOTIFY) {
                if (n<int(sizeof(hfi_msg_event_notify_pkt))) return -165;
                if (p[3]==HFI_EVENT_SYS_ERROR || p[3]==HFI_EVENT_SESSION_ERROR) {
                    d.code=r.error=p[4]; return -166;
                }
                if (p[2]!=sid) return -168;
                if (p[3]==HFI_EVENT_SESSION_SEQUENCE_CHANGED) {
                    if (const int rc=sourceChange(d,p,size_t(n))) return rc;
                    if (expected!=HFI_MSG_EVENT_NOTIFY) return -236;
                    return 0;
                }
                continue;
            }
            if (p[2]!=sid || n<16) return -168;
            if (p[1]==HFI_MSG_SESSION_EMPTY_BUFFER) {
                if (n<int(sizeof(hfi_msg_session_empty_buffer_done_pkt))) return -237;
                hfi_msg_session_empty_buffer_done_pkt b{};
                memcpy(&b,p,sizeof(b));
                if (p[3]) {r.error=d.code=p[3];return -238;}
                if (b.packet_buffer!=0xdeadb000u) {
                    if (b.input_tag>=clip.count || b.packet_buffer!=inputs[b.input_tag].address ||
                        (returned&(1u<<b.input_tag))) return -239;
                    returned|=1u<<b.input_tag;
                    ++d.in;
                }
            } else if (p[1]==HFI_MSG_SESSION_FILL_BUFFER) {
                if (n<int(sizeof(hfi_msg_session_fbd_uncompressed_plane0_pkt))) return -240;
                hfi_msg_session_fbd_uncompressed_plane0_pkt frame{};
                memcpy(&frame,p,sizeof(frame));
                if (const int rc=picture(frame)) return rc;
            } else if (p[1]==expected) {
                if (expected==HFI_MSG_SESSION_RELEASE_BUFFERS &&
                    (n<int(sizeof(hfi_msg_session_release_buffers_done_pkt)) || p[4]!=1 ||
                     (n>=24 && p[5]!=awaitingRelease))) return -269;
                if (p[3]) {d.code=r.error=p[3];return -241;}
                return 0;
            } else return -242;
            if (expected==kFrameDone && d.in==clip.count && d.pic==clip.count && d.eos) return 0;
        }
        return -243;
    }
    int picture(const hfi_msg_session_fbd_uncompressed_plane0_pkt &frame) {
        d.stream=frame.stream_id;
        d.tag=frame.output_tag;
        d.flags|=frame.flags;
        if (frame.error_type) {r.error=d.code=frame.error_type;return -244;}
        if (frame.flags&HFI_BUFFERFLAG_DATACORRUPT) return -245;
        if (frame.flags&HFI_BUFFERFLAG_EOS) ++d.eos;
        if (d.stream>1) return -246;
        if (!frame.filled_len && d.eos) return 0;
        const auto *bufs=d.stream ? outputs : dpbs;
        if (d.tag>=(d.stream ? outCount : dpbCount)) return -247;
        const auto &b=bufs[d.tag];
        if (frame.packet_buffer!=b.address || frame.offset>b.capacity ||
            frame.filled_len>b.capacity-frame.offset) return -248;
        if (!d.stream) {++d.references;return 0;}
        if (!frame.filled_len) return 0;
        ++d.out;
        d.pts=(uint64_t(frame.time_stamp_hi)<<32)|frame.time_stamp_lo;
        d.filled=frame.filled_len;
        const uint32_t payload=fmt.src_width*fmt.src_height*3u/(fmt.ten_bit ? 1u : 2u);
        if (b.address<memory.iova || d.filled<payload) return -249;
        const uint64_t pos=uint64_t(b.address-memory.iova)+frame.offset;
        if (pos+payload>memory.used) return -250;
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        if (d.pts<timestamp || (d.pts-timestamp)%interval ||
            (d.pts-timestamp)/interval>=clip.count) return -257;
        const unsigned index=unsigned((d.pts-timestamp)/interval);
        if (displayed&(1u<<index)) return -257;
        displayed|=1u<<index;
        if (check(memory.cpu+pos,payload,clip.reference+index*32,d.digest)) d.matches |= 1u<<index;
        ++d.pic;
        d.matched=d.matches==(1u<<clip.count)-1;
        return 0;
    }
    int take(gk_gen1_buffer &b,qcom_iris_buffer type,unsigned index) {
        uint32_t size=qcom_iris_buffer_size(&fmt,type);
        // iris_vdec_input_sizeimage: the bounded fixture fits below the
        // 720p floor. No need to reserve 6.75 MiB for every small AU.
        if (type==QcomIrisBufInput && size>=0x100000) size=0x100000;
        if (!size || size>FrameArena::limit || !memory.cpu || memory.iova<0x25c00000u ||
            memory.iova>0xe0000000u-FrameArena::limit) return -251;
        const uint32_t span=(size+4095)&~4095u;
        if (memory.used>FrameArena::limit-span) return -252;
        b={type,index,memory.iova+memory.used,size,0,0,0};
        memory.used+=span;
        d.allocated=memory.used;
        return 0;
    }
    bool intact() const {
        uint32_t pos=0;
        for (unsigned i=0;i<clip.count;++i) {
            const auto &b=inputs[i];
            if (b.address<memory.iova || b.bytes>clip.length-pos) return false;
            const auto *ptr=memory.cpu+(b.address-memory.iova);
            if (memory.sync) memory.sync(ptr,b.bytes);
            if (memcmp(ptr,clip.bytes+pos,b.bytes)) return false;
            pos+=b.bytes;
        }
        return pos==clip.length;
    }
    int begin(unsigned stage) {
        if (stage<7 || stage>9 || !clip.bytes || !clip.length || !clip.reference || !check || memory.used ||
            !clip.count || clip.count>4 || (clip.count>1 && !clip.lengths)) return -253;
        fmt.codec=stage==7 ? QcomIrisCodecH264 : QcomIrisCodecHevc;
        // Follow gaokun3/linux 0010 and the live session. Before
        // the first sequence event HEVC starts with NV12 defaults.
        // Select TP10 UBWC/P010 only on the firmware's depth report.
        fmt.ten_bit=false;
        fmt.src_width=fmt.dst_width=fmt.crop_width=384;
        fmt.src_height=fmt.dst_height=fmt.crop_height=256;
        fmt.num_vpp_pipe=4; fmt.max_mbpf=138240; fmt.stage=1;
        fmt.output_min_count=qcom_iris_buffer_count(&fmt,QcomIrisBufOutput);
        r.phase=11;
        auto open=session_open_packet(&inst,stage==7 ? HFI_VIDEO_CODEC_H264 : HFI_VIDEO_CODEC_HEVC);
        if (int rc=write(this,&open,sizeof(open))) return rc;
        if (int rc=receiveUntil(HFI_MSG_SYS_SESSION_INIT)) return rc;
        r.phase=12;
        if (int rc=gk_gen1_configure(&channel,&fmt,false)) return rc;
        const qcom_iris_buffer internal[]={QcomIrisBufPersist,QcomIrisBufBin,QcomIrisBufScratch1};
        gk_gen1_buffer scratch[3]{};
        for (unsigned i=0;i<3;++i) {
            if (int rc=take(scratch[i],internal[i],0)) return rc;
            if (int rc=gk_gen1_queue(&channel,&scratch[i])) return rc;
        }
        r.phase=13;
        if (int rc=command(HFI_CMD_SESSION_LOAD_RESOURCES,HFI_MSG_SESSION_LOAD_RESOURCES)) return rc;
        r.phase=14;
        if (int rc=command(HFI_CMD_SESSION_START,HFI_MSG_SESSION_START)) return rc;
        r.phase=15;
        uint32_t pos=0;
        for (unsigned i=0;i<clip.count;++i) {
            auto &b=inputs[i];
            if (int rc=take(b,QcomIrisBufInput,i)) return rc;
            b.bytes=clip.lengths ? clip.lengths[i] : clip.length;
            if (!b.bytes || b.bytes>b.capacity || b.bytes>clip.length-pos) return -254;
            memcpy(memory.cpu+(b.address-memory.iova),clip.bytes+pos,b.bytes);
            b.timestamp=timestamp+i*interval;
            pos+=b.bytes;
        }
        if (!intact()) return -262;
        d.copied=1;
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        for (unsigned i=0;i<clip.count;++i) {
            if (int rc=gk_gen1_queue(&channel,&inputs[i])) return rc;
        }
        if (int rc=receiveUntil(HFI_MSG_EVENT_NOTIFY)) return rc;
        if (d.width!=fmt.src_width || d.height!=fmt.src_height ||
            d.bitDepth!=(stage==9 ? HFI_BITDEPTH_10 : HFI_BITDEPTH_8)) return -255;
        fmt.ten_bit=d.bitDepth==HFI_BITDEPTH_10;
        r.phase=16;
        fmt.fw_min_count=d.fwMin;
        fmt.output_min_count=qcom_iris_buffer_count(&fmt,QcomIrisBufOutput);
        dpbCount=qcom_iris_buffer_count(&fmt,QcomIrisBufDpb);
        outCount=fmt.output_min_count;
        if (outCount<clip.count+1) outCount=clip.count+1;
        if (!dpbCount || !outCount || dpbCount>kMax || outCount>kMax) return -256;
        if (int rc=gk_gen1_configure(&channel,&fmt,true)) return rc;
        // Linux iris_process_streamon_output calls
        // iris_alloc_and_queue_input_int_bufs even on the first IPSC.
        // PERSIST stays owned. Do not reuse either scratch area until
        // both RELEASE_BUFFERS acknowledgements have arrived.
        for (unsigned i=1;i<3;++i) {
            awaitingRelease=scratch[i].address;
            if (int rc=gk_gen1_unset(&channel,&scratch[i])) return rc;
            if (int rc=receiveUntil(HFI_MSG_SESSION_RELEASE_BUFFERS)) return rc;
            ++d.rebound;
        }
        awaitingRelease=0;
        for (unsigned i=1;i<3;++i) {
            if (scratch[i].capacity!=qcom_iris_buffer_size(&fmt,internal[i])) return -270;
            memset(memory.cpu+(scratch[i].address-memory.iova),0,scratch[i].capacity);
            if (int rc=gk_gen1_queue(&channel,&scratch[i])) return rc;
        }
        if (int rc=gk_gen1_controls(&channel,&fmt)) return rc;
        if (int rc=command(HFI_CMD_SESSION_CONTINUE)) return rc;
        r.phase=17;
        for (unsigned i=0;i<dpbCount;++i) {
            if (int rc=take(dpbs[i],QcomIrisBufDpb,i)) return rc;
            if (int rc=gk_gen1_queue(&channel,&dpbs[i])) return rc;
        }
        for (unsigned i=0;i<outCount;++i) {
            if (int rc=take(outputs[i],QcomIrisBufOutput,i)) return rc;
            if (int rc=gk_gen1_queue(&channel,&outputs[i])) return rc;
        }
        r.phase=18;
        if (int rc=gk_gen1_eos(&channel)) return rc;
        if (int rc=receiveUntil(kFrameDone)) return rc;
        r.phase=19;
        hfi_session_flush_pkt flush{{{sizeof(flush),HFI_CMD_SESSION_FLUSH},sid},HFI_FLUSH_ALL};
        if (int rc=write(this,&flush,sizeof(flush))) return rc;
        if (int rc=receiveUntil(HFI_MSG_SESSION_FLUSH)) return rc;
        r.phase=20;
        if (int rc=command(HFI_CMD_SESSION_STOP,HFI_MSG_SESSION_STOP)) return rc;
        if (int rc=command(HFI_CMD_SESSION_RELEASE_RESOURCES,HFI_MSG_SESSION_RELEASE_RESOURCES)) return rc;
        if (int rc=command(HFI_CMD_SYS_SESSION_END,HFI_MSG_SYS_SESSION_END)) return rc;
        ++r.sessions;
        if (d.in!=clip.count || d.out!=clip.count || d.pic!=clip.count || !d.matched || !d.eos) return -257;
        return 0;
    }
};

// Reopen a decoder without cycling PIL, the bus or its IOMMU. Reuse the
// workspace only after STOP, RELEASE_RESOURCES and END all completed.
inline int decodeRuns(iris_core &core, FrameArena &mem, const Clip &clip, PictureCheck check,
                      unsigned codecStage, unsigned count) {
    if (!core.report || !count || count>3 || codecStage<7 || codecStage>9) return -267;
    auto &r=*core.report;
    for (unsigned i=0;i<count;++i) {
        if (i) {
            if (!mem.cpu || !mem.used || mem.used>FrameArena::limit || r.sessions!=i ||
                r.verified!=clip.count*i) return -268;
            memset(mem.cpu,0,mem.used);
            mem.used=0;
            const auto prev=r.dec;
            r.dec={};
            r.dec.mode=prev.mode;
            r.dec.waits=prev.waits;
            r.dec.wakeups=prev.wakeups;
            r.dec.timeout=prev.timeout;
        }
        Decoder decoder{core,mem,clip,check,r,r.dec,Decoder::firstSid+i};
        int rc=decoder.begin(codecStage);
        if (r.dec.copied) {
            r.dec.copied=decoder.intact() ? 2u : 3u;
            if (!rc && r.dec.copied!=2) rc=-263;
        }
        if (rc) return rc;
        r.verified+=r.dec.pic;
    }
    return 0;
}
} // namespace gaokun::video::gen1
