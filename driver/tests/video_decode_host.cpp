// SPDX-License-Identifier: GPL-2.0-only
// HFI protocol test only. Real planes are verified by the on-device SHA-256 check.
#include "GaokunVideoDecode.h"
#include <cstdio>
#include <cassert>
#include <initializer_list>
using namespace gaokun::video;
using namespace gaokun::video::gen1;
namespace {
alignas(4096) uint8_t ringMemory[0x400000], store[FrameArena::limit];
uint32_t ids[4], src[4], dst[4];
unsigned batch=1, sid=3;
bool notified=false;
unsigned stage;
enum Scenario {Valid, StaleRelease, MissingRelease, ShortEvent, ShortPicture, WrongSession, NoSignal, InvalidReference,
               StalePic, BadTag, LongPic, BadTime, NoPicture, Damaged} mode;
auto *table=reinterpret_cast<qcom_iris_queue_table *>(ringMemory);
uint32_t *ring(unsigned i) {
    return reinterpret_cast<uint32_t *>(ringMemory+sizeof(*table)+QCOM_IRIS_IFACEQ_QUEUE_SIZE*i);
}
uint32_t *reply(uint32_t type,unsigned size) {
    auto &h=table->q_hdr[1];
    auto *data=ring(1)+h.write_idx;
    assert(size>=12 && !(size&3) && h.write_idx+size/4<h.q_size);
    memset(data,0,size);
    data[0]=size;
    data[1]=type;
    data[2]=(mode==WrongSession ? 17 : sid);
    h.write_idx+=size/4;
    return data;
}
uint32_t read(void *,uint32_t off) {assert(off==0xb000c);return 4;}
void writeReg(void *,uint32_t off,uint32_t value) {
    assert(value==1);
    if (off==0xa001c) return;
    assert(off==0xa0150);
    auto &h=table->q_hdr[0];
    const auto *c=ring(0)+h.read_idx;
    assert(c[0]==(h.write_idx-h.read_idx)*4 && c[2]==sid);
    h.read_idx=h.write_idx;
    if (mode==NoSignal) return;
    switch (c[1]) {
    case HFI_CMD_SYS_SESSION_INIT:
        assert(c[3]==2 && c[4]==(stage==7 ? HFI_VIDEO_CODEC_H264 : HFI_VIDEO_CODEC_HEVC));
        notified=false;
        reply(HFI_MSG_SYS_SESSION_INIT,20); break;
    case HFI_CMD_SESSION_LOAD_RESOURCES: reply(HFI_MSG_SESSION_LOAD_RESOURCES,16); break;
    case HFI_CMD_SESSION_START: reply(HFI_MSG_SESSION_START,16); break;
    case HFI_CMD_SESSION_STOP: reply(HFI_MSG_SESSION_STOP,16); break;
    case HFI_CMD_SESSION_RELEASE_RESOURCES: reply(HFI_MSG_SESSION_RELEASE_RESOURCES,16); break;
    case HFI_CMD_SYS_SESSION_END: reply(HFI_MSG_SYS_SESSION_END,16); ++sid; break;
    case HFI_CMD_SESSION_RELEASE_BUFFERS: {
        assert(c[0]==36 && (c[3]==6 || c[3]==7) && c[6]==1 && c[7]==1);
        if (mode==MissingRelease) break;
        auto *m=reply(HFI_MSG_SESSION_RELEASE_BUFFERS,24);
        m[4]=1;m[5]=c[8]+(mode==StaleRelease ? 4096 : 0);
        break;
    }
    case HFI_CMD_SESSION_FLUSH: reply(HFI_MSG_SESSION_FLUSH,20)[4]=HFI_FLUSH_ALL; break;
    case HFI_CMD_SESSION_SET_PROPERTY:
        if (c[4]==HFI_PROPERTY_PARAM_UNCOMPRESSED_FORMAT_SELECT) {
            const bool p010=stage==9 && notified;
            if (c[5]==HFI_BUFFER_OUTPUT)
                assert(c[6]==(p010 ? HFI_COLOR_FORMAT_YUV420_TP10_UBWC : HFI_COLOR_FORMAT_NV12_UBWC));
            else {
                assert(c[5]==HFI_BUFFER_OUTPUT2);
                assert(c[6]==(p010 ? HFI_COLOR_FORMAT_P010 : HFI_COLOR_FORMAT_NV12));
            }
        }
        break;
    case HFI_CMD_SESSION_SET_BUFFERS:
    case HFI_CMD_SESSION_CONTINUE: break;
    case HFI_CMD_SESSION_EMPTY_BUFFER:
        if (c[5]&HFI_BUFFERFLAG_EOS) {
            if (mode==NoPicture) return;
            if (mode==ShortPicture) {reply(HFI_MSG_SESSION_FILL_BUFFER,16);return;}
            for (unsigned i=0;i<batch;++i) {
                hfi_msg_session_fbd_uncompressed_plane0_pkt b{};
                auto *p=reply(HFI_MSG_SESSION_FILL_BUFFER,sizeof(b));
                b.stream_id=1;
                if (i+1==batch) b.flags=HFI_BUFFERFLAG_EOS;
                if (mode==Damaged) b.flags|=HFI_BUFFERFLAG_DATACORRUPT;
                b.output_tag=mode==BadTag ? 128 : i;
                b.packet_buffer=dst[i]+(mode==StalePic ? 4096 : 0);
                b.time_stamp_lo=uint32_t(Decoder::timestamp+Decoder::interval*i)+(mode==BadTime);
                b.filled_len=ids[3]+unsigned(mode==LongPic);
                memcpy(p+3,reinterpret_cast<const uint8_t *>(&b)+12,sizeof(b)-12);
            }
        } else {
            assert(c[11]<batch);
            src[c[11]]=c[12];
            if (c[11]) break;
            auto *p=reply(HFI_MSG_EVENT_NOTIFY,mode==ShortEvent ? 28 : 76);
            p[3]=HFI_EVENT_SESSION_SEQUENCE_CHANGED;
            p[4]=HFI_EVENT_DATA_SEQUENCE_CHANGED_INSUFFICIENT_BUF_RESOURCES;
            p[5]=3;p[6]=HFI_PROPERTY_PARAM_FRAME_SIZE;
            if (mode==ShortEvent) return;
            p[7]=HFI_BUFFER_INPUT;p[8]=384;p[9]=256;
            p[10]=HFI_PROPERTY_PARAM_VDEC_PIXEL_BITDEPTH;
            p[11]=HFI_BUFFER_OUTPUT;p[12]=stage==9 ? HFI_BITDEPTH_10 : HFI_BITDEPTH_8;
            p[13]=HFI_PROPERTY_PARAM_VDEC_DPB_COUNTS;
            p[18]=6;notified=true;
        }
        break;
    case HFI_CMD_SESSION_FILL_BUFFER:
        if (c[3]==1 && c[7]<batch) {
            dst[c[7]]=c[8];ids[3]=c[5];
            auto *p=reply(HFI_MSG_SESSION_EMPTY_BUFFER,sizeof(hfi_msg_session_empty_buffer_done_pkt));
            p[6]=c[7];p[7]=src[c[7]];
        }
        break;
    default: assert(false);
    }
}
bool check(const uint8_t *buf,uint32_t n,const uint8_t *,uint32_t &) {
    assert(buf>=store && buf+n<=store+sizeof(store));
    assert(n==(stage==9 ? 294912u : 147456u));
    return mode!=InvalidReference;
}
bool wake(unsigned ms) {assert(ms>0);return false;}
void delay(void *,unsigned) {assert(false);}
int run(Scenario test) {
    mode=test; sid=3;
    memset(ringMemory,0,sizeof(ringMemory));
    memset(ids,0,sizeof(ids));
    static iris_core core{};
    BootReport report{};
    qcom_iris_vpu_io io{nullptr,read,writeReg,delay};
    core.io=&io;core.report=&report;core.q={ringMemory,0x25800000};
    core.waitIrq=wake;
    qcom_iris_queues_init(&core.q,nullptr);
    const uint8_t marker[]={1,2,3,4};
    uint8_t reference[4*32]{};
    uint32_t lengths[4]={1,1,1,1};
    const Clip clip{marker,sizeof(marker),reference,batch>1 ? lengths : nullptr,batch};
    FrameArena frames{store,0x25c00000,0};
    const auto rc=decodeRuns(core,frames,clip,check,stage,3);
    if (!rc) {
        assert(report.sessions==3 && report.verified==3*batch && report.dec.matched && report.dec.pic==batch);
        assert(report.dec.rebound==2 && report.dec.changes==1 && report.dec.fwMin==6 && report.dec.eos);
        assert(frames.used && frames.used<sizeof(store));
    }
    return rc;
}
}
int main() {
    for (batch=1;batch<=4;batch*=4) for (stage=7;stage<=9;++stage) {
        assert(!run(Valid));
        for (auto test:{StaleRelease,MissingRelease,ShortEvent,ShortPicture,WrongSession,NoSignal,InvalidReference,
                        StalePic,BadTag,LongPic,BadTime,NoPicture,Damaged}) assert(run(test));
    }
    puts("PASS Gen1 source change, DPB and picture association, IRQ timeout, drain and cleanup");
}
