// SPDX-License-Identifier: GPL-2.0-only
// Run via iris_queue_load.py. Firmware, waits and clocks are simulated.
#include <cassert>
#include <cerrno>
#include <cstdio>
#include <algorithm>
#include "GaokunVideoBoot.h"
#include "GaokunIrisLive.h"
#include "GaokunVideoPackets.h"
#include "QcomIrisCore.h"

using namespace gaokun::video;
using Session=qcom_iris_session;
// Local tags only. This test neither builds nor interprets firmware commands.
enum { HFI_BITDEPTH_10=10, HFI_MSG_EVENT_NOTIFY=11, HFI_EVENT_SYS_ERROR=12,
       Sm8550VideoStepRate=1 };
constexpr uint32_t Depth8=0x80008, Depth10=0xa000a;
bool sm8550_video_cc_mvs0_rate_supported(uint32_t) {return true;}
#include "power.inc"

int submitResult=0;
int gk_gen1_queue(const gk_gen1_channel *,const gk_gen1_buffer *) {return submitResult;}
qcom_iris_buffer_query gk_iris_query(const Session *) {return {};}
uint32_t qcom_iris_buffer_count(const qcom_iris_buffer_query *,qcom_iris_buffer) {return 8;}
uint32_t qcom_iris_buffer_size(const qcom_iris_buffer_query *,qcom_iris_buffer) {return 1u<<24;}
#include "session.inc"

// Only unmatched replies are injected. Any attempted session dispatch is a bug.
int gk_iris_reply(Session *,const void *,uint32_t) {assert(false);return -1;}
void qcom_iris_session_fail(Session *,uint32_t) {assert(false);}
namespace gen1 {
#include "core.inc"
}
namespace gaokun::video {
struct VideoShutdown {
    struct {
        struct {unsigned mvs0_hz,mvs0_div,failed_step; bool configured,controller_on;} cc;
        bool setRate(int,unsigned) const {assert(false);return false;}
    } run;
    int io;
};
}
struct {
    qcom_iris_core api;
    gen1::iris_core *transport;
    unsigned lock,cycles,replies,late,fault;
    bool running,starting,winding,leases;
    int result;
} owner{};
struct {uint32_t sourceMHz,coreMHz,demandMHz,switches,errors;} dvfs{};
uint64_t tick;
unsigned sleeps,clears,waits;
bool locked,edge;
void (*afterUnlock)();
void IOLockLock(unsigned) {assert(!locked);locked=true;}
void IOLockUnlock(unsigned) {assert(locked);locked=false;if (afterUnlock) afterUnlock();}
void IOLockWakeup(unsigned,void *,bool) {assert(locked);}
void IOSleep(unsigned ms) {assert(!locked && ms==1); ++sleeps; tick+=ms;}
uint64_t nowMs() {return tick;}
uint64_t mach_absolute_time() {return tick;}
uint64_t deadline(unsigned ms) {return tick+ms;}
bool vccDvfsEnabled() {return true;}
uint32_t qcom_iris_vpu_clear(const qcom_iris_vpu_io *) {assert(locked); ++clears;return 0;}
bool qcom_iris_vpu_watchdog(unsigned) {return false;}
void abortCore(uint32_t code) {owner.fault=code;}
#include "runtime.inc"

static unsigned failures;
#define CHECK(expr) do { if (!(expr)) {++failures;printf("FAIL line %d: %s\n",__LINE__,#expr);} } while (0)

void resize(Session &s,unsigned width,unsigned height,bool ten) {
    // Inject post-flush fields at the boundary before notify updates coded sizes.
    s.sub_state=QcomIrisSubDrc|QcomIrisSubDrcLast;
    auto &g=s.g1;
    g.changing=true;g.progressive=1;g.next_count=8;
    g.next_width=width;g.next_height=height;g.depth=ten ? HFI_BITDEPTH_10 : 0;
    assert(!notify(&s) && s.crop_width==width && s.crop_height==height);
    g.changing=false;s.sub_state=0;
}
void init(Session &s,unsigned id) {
    static const auto ops=[] {
        qcom_iris_session_ops o{};
        o.send=[](void *,const void *,uint32_t){return 0;};
        o.allocate=[](void *,uint32_t,uint64_t *,void **){return -1;};
        o.release=[](void *,void *){};
        o.signal=[](void *,Session *){};
        o.wait=[](void *,Session *,unsigned){return false;};
        return o;
    }();
    s.ops=&ops;s.session_id=id;s.codec=QcomIrisCodecHevc;s.num_vpp_pipe=4;
    s.state=QcomIrisStreaming;s.g1.streaming=true;
    resize(s,640,360,false);
}
int submit(Session &s,unsigned idx,unsigned size) {
    return qcom_iris_session_queue_input(&s,idx,0x30000000u+idx*(4u<<20),4u<<20,0,size,idx+1,0);
}
void frames(Session &s,unsigned count,unsigned peak) {
    for (unsigned i=0;i<count;++i) {
        assert(!submit(s,0,i ? 4096 : peak));
        s.g1.input[0]={}; // simulated firmware return
    }
}
void peakOnly() {
    Session s{};
    init(s,1);
    owner={};owner.api.sessions[0]=&s;
    auto normal=computeVideoDemandLocked(1000);
    assert(normal>0 && normal<kVideoCoreRatesHz[0]);
    assert(!submit(s,0,2u<<20));
    auto peak=computeVideoDemandLocked(1499);
    assert(peak>kVideoCoreRatesHz[1] && peak<kVideoCoreRatesHz[2]);
    assert(submit(s,0,4u<<20)==-EBUSY && s.g1.queued_peak_bytes==2u<<20);
    assert(computeVideoDemandLocked(1500)<peak && s.g1.measured_fps==2);
    assert(s.g1.measured_peak_bytes==2u<<20 && s.g1.input[0].iova);
    s.g1.input[0]={}; // delayed return with no subsequent frame
    assert(!computeVideoDemandLocked(2000) && !s.g1.measured_peak_bytes);
    resize(s,3840,2160,true);
    assert(!computeVideoDemandLocked(2001)); // resize itself is not an input
    frames(s,1,4096);
    assert(computeVideoDemandLocked(2002)==kVideoMaxCoreHz);
    printf("peak-only normal=%u peak=%u idle=0\n",normal,peak);
    owner={};
}

void load(bool reversed,bool resume) {
    Session heavy{},other{};
    init(heavy,1);init(other,2);
    owner={};
    owner.api.sessions[reversed]=&heavy;
    owner.api.sessions[!reversed]=&other;
    assert(computeVideoDemandLocked(1000)>0);
    resize(heavy,3840,2160,true);
    VideoClockGovernor gov{};
    for (unsigned t=1500;t<=3500;t+=500) {
        frames(heavy,30,2u<<20);
        if (!resume && t==1500) frames(other,30,3u<<20);
        auto hz=computeVideoDemandLocked(t);
        assert(hz==kVideoMaxCoreHz && gov.step(t,hz)==kVideoSourceRatesHz[3]);
    }
    const auto prior=other.g1.rate_window_ms;
    owner.api.sessions[reversed]=nullptr;
    if (resume) {
        resize(other,3840,2160,true);
        // Eight delayed completions fill the input slots, including the peak AU.
        for (unsigned i=0;i<8;i++) assert(!submit(other,i,i ? 4096 : 2u<<20));
        assert(submit(other,0,4u<<20)==-EBUSY && other.g1.queued_frames==8);
        for (auto &slot:other.g1.input) slot={};
        submitResult=-EIO;
        assert(submit(other,0,4u<<20)==-EIO && !other.g1.input[0].iova);
        submitResult=0;
        frames(other,22,4096);
        assert(other.g1.queued_peak_bytes==2u<<20 && other.g1.queued_frames==30);
    }
    auto hz=computeVideoDemandLocked(4000);
    auto src=gov.step(4000,hz);
    printf("slot=%u resume=%u prior=%llu fps=%u peak=%u demand=%u source=%u\n",
           unsigned(!reversed),unsigned(resume),(unsigned long long)prior,other.g1.measured_fps,
           other.g1.measured_peak_bytes,hz,src);
    CHECK(prior==3500);
    CHECK(other.g1.measured_fps==(resume ? 60u : 0u));
    CHECK(other.g1.measured_peak_bytes==(resume ? 2u<<20 : 0u));
    CHECK(hz==(resume ? kVideoMaxCoreHz : 0u));
    CHECK(src==(resume ? kVideoSourceRatesHz[3] : kVideoDefaultSourceHz));
    assert(!computeVideoDemandLocked(4500) && !other.g1.queued_frames);
    owner={};
}

alignas(4096) static uint8_t memory[QCOM_IRIS_QUEUE_BYTES];
// Drive the real pump at its 100 ms timeout cadence. Multiple 1080p streams
// together saturate demand. The last slot then takes over a 4K stream.
void fullTable() {
    static Session streams[QcomIrisMaxSessions]{};
    constexpr unsigned last=QcomIrisMaxSessions-1;
    owner={};tick=1000;sleeps=clears=waits=0;
    for (unsigned i=0;i<=last;++i) {
        init(streams[i],i+1);
        owner.api.sessions[i]=&streams[i];
    }
    BootReport report{};
    gen1::iris_core core{};
    core.report=&report;
    core.q={memory,0x25800000};
    qcom_iris_queues_init(&core.q,nullptr);
    core.waitIrq=[](unsigned ms) {
        assert(!locked && ms==100 && ++waits<100);
        // Simulate a submitter taking the owner lock during the wait.
        IOLockLock(owner.lock);
        auto &s=streams[last];
        if (tick==1500) {
            CHECK(dvfs.demandMHz==444); // sum exceeds cap even though each stream is below it
        } else if (tick==3500) {
            printf("sessions=%u fps=%u demandMHz=%u peak=%u\n",unsigned(QcomIrisMaxSessions),
                   s.g1.measured_fps,dvfs.demandMHz,s.g1.measured_peak_bytes);
            CHECK(s.g1.measured_fps==60 && dvfs.demandMHz==444);
            CHECK(s.g1.measured_peak_bytes==2u<<20 && s.g1.measured_bps==2*((2u<<20)+29*4096));
        } else if (tick==4000) {
            assert(!dvfs.demandMHz && !s.g1.measured_peak_bytes && !s.g1.queued_frames);
            owner.api.sessions[last]=nullptr;
        }
        tick+=ms;
        if (tick<=3500) {
            for (unsigned i=0;i<last;++i) {
                if (tick==1100) resize(streams[i],1920,1080,false);
                if (tick<3500) frames(streams[i],6,4096);
                else owner.api.sessions[i]=nullptr;
            }
            if (tick==3100) resize(s,3840,2160,true);
            if (tick>=3100) frames(s,6,tick==3100 ? 2u<<20 : 4096);
        }
        IOLockUnlock(owner.lock);
        return false;
    };
    assert(!pump(core,nullptr) && !locked && !owner.fault && !sessions());
    assert(!clears && !sleeps && !report.dec.wakeups && tick==4100+QCOM_IRIS_AUTOSUSPEND_MS);
}

void inject(unsigned id,unsigned count,bool append=false) {
    auto *table=reinterpret_cast<qcom_iris_queue_table *>(memory);
    auto &h=table->q_hdr[id];
    auto *ring=reinterpret_cast<uint32_t *>(memory+sizeof(*table)+id*QCOM_IRIS_IFACEQ_QUEUE_SIZE);
    if (!append) h.read_idx=h.write_idx=h.q_size-2;
    assert(h.read_idx==h.write_idx);
    assert(count*4<h.q_size);
    for (unsigned i=0;i<count;i++)
        for (auto v:{16u,0u,i+1,0u}) {
            ring[h.write_idx]=v;
            h.write_idx=(h.write_idx+1)%h.q_size;
        }
}
// A producer posts after the last packet was read, while the IRQ is masked.
// No further frame or edge will arrive to hide a needless wait.
void lateTail() {
    owner={};tick=1000;sleeps=clears=waits=0;
    BootReport report{};
    gen1::iris_core core{};
    core.report=&report;
    core.q={memory,0x25800000};
    qcom_iris_queues_init(&core.q,nullptr);
    inject(QcomIrisMsgQ,256);
    static uint64_t posted,handled;
    posted=handled=0;
    afterUnlock=[] {
        if (!posted && owner.replies==256) {
            posted=tick;
            inject(QcomIrisMsgQ,1,true);
        } else if (!handled && owner.replies==257) {
            handled=tick;
        }
    };
    core.waitIrq=[](unsigned ms) {
        assert(!locked && ms==100 && waits<20);
        if (!waits++) return true;
        tick+=ms;
        return false;
    };
    assert(!pump(core,nullptr) && !locked && !owner.fault && !pending(core));
    afterUnlock=nullptr;
    assert(owner.replies==257 && owner.late==257 && report.dec.wakeups==1);
    assert(posted && handled>=posted && clears==2);
    printf("tail-after-unlock delay=%llu sleeps=%u\n",(unsigned long long)(handled-posted),sleeps);
    CHECK(handled-posted<=1 && sleeps==1);
}
void batch(unsigned messages,unsigned debug,bool irq=true) {
    owner={};tick=1000;sleeps=clears=waits=0;edge=irq;
    BootReport report{};
    gen1::iris_core core{};
    core.report=&report;
    core.q={memory,0x25800000};
    qcom_iris_queues_init(&core.q,nullptr);
    inject(QcomIrisMsgQ,messages);
    inject(QcomIrisDbgQ,debug);
    core.waitIrq=[](unsigned ms) {
        assert(!locked && ms==100 && waits<20);
        if (!waits++) {if (!edge) tick+=ms;return edge;}
        tick+=ms;
        return false;
    };
    assert(!pump(core,nullptr) && !locked && !owner.fault && !pending(core));
    assert(owner.replies==messages && owner.late==messages && report.dec.wakeups==unsigned(irq));
    auto rounds=std::max((messages+255)/256,(debug+63)/64);
    printf("msg=%u dbg=%u irq=%u sleeps=%u clears=%u\n",messages,debug,unsigned(irq),sleeps,clears);
    const auto *q=reinterpret_cast<qcom_iris_queue_table *>(memory)->q_hdr;
    assert(q[QcomIrisMsgQ].rx_req==1 && !q[QcomIrisDbgQ].rx_req);
    CHECK(q[QcomIrisMsgQ].read_idx==q[QcomIrisMsgQ].write_idx);
    CHECK(q[QcomIrisDbgQ].read_idx==q[QcomIrisDbgQ].write_idx);
    CHECK(clears==rounds && sleeps+1==rounds);
}
int main() {
    peakOnly();
    for (bool reversed:{false,true}) for (bool resume:{false,true}) load(reversed,resume);
    fullTable();
    for (unsigned n:{1,255,256,257,512,515,65535}) batch(n,0);
    batch(256,64,false);
    batch(256,65);
    batch(512,129);
    batch(0,65,false);
    lateTail();
    if (failures) return 1;
    puts("PASS Gen1 load windows, delayed buffers, resize, single edge and idle tails");
}
