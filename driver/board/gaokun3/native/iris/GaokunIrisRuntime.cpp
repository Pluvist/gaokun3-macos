// SPDX-License-Identifier: GPL-2.0-only
// The core's command, memory and interrupt owner for the optional
// QcomIris media/VideoToolbox host. No userspace-selected bus addresses.
#include <IOKit/IOLib.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <kern/thread.h>
#include <kern/task.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <sys/errno.h>
#ifdef KERNEL
#include <pexpert/pexpert.h>
#endif
#include "QcomIrisDevice.h"
#include "GaokunIrisLive.h"
#include "GaokunIrisRuntime.h"
#include "GaokunVideoHfi.h"
#include "GaokunVideoPower.h"
#include "GaokunPinnedDma.h"
#include "GaokunVideoBoard.h"

extern "C" int vt_paravirt_attach(void);
extern "C" volatile uint32_t vt_paravirt_stage, vt_paravirt_opens, vt_paravirt_messages;
extern "C" volatile uint32_t iris_media_stats[14];
extern "C" volatile uint32_t vt_host_frames_out, vt_host_errors;
extern "C" volatile uint32_t vt_host_frames_dropped, vt_host_frames_skipped, vt_host_error_stage, vt_host_dbuf_cancelled;
extern "C" volatile int32_t vt_host_error_value;
extern "C" bool gaokun_iris_hevc_enabled();
extern "C" int gaokun_vt_info_read(char *,size_t);
extern "C" int gaokun_video_dvfs_read(char *,size_t);
extern "C" void gk_iris_notify_media_burst(void);
#ifndef GK_IRIS_CUSTOM_PERF_HOOKS
extern "C" __attribute__((weak)) void gaokun_perf_notify_media_burst(unsigned) {}
extern "C" __attribute__((weak)) void gaokun_dcvs_notify_submit(void) {}
#else
extern "C" void gaokun_perf_notify_media_burst(unsigned);
extern "C" void gaokun_dcvs_notify_submit(void);
#endif

namespace {
using namespace gaokun::video;
struct Lease {
    QcomIrisBuffer buffer;
    Lease *next;
};
struct Owner {
    IOLock *lock=nullptr;
    qcom_iris_core api{};
    gen1::iris_core *transport=nullptr;
    Lease *leases=nullptr;
    uint64_t bytes=0;
    uint32_t maps=0, cycles=0, replies=0, late=0;
    uint64_t retryAt=0; // owner.lock, no background restart
    uint32_t fault=0;
    int result=0;
    bool starting=false, running=false, winding=false;
};
Owner owner{};
bool installed=false, online=false;
// Keep observed test qualifications distinct from registered capabilities.
unsigned mask=0, offered=0;
unsigned qualified() {return __atomic_load_n(&mask,__ATOMIC_ACQUIRE);}
int gVccDvfsCached=-1, gMediaBurstCached=-1;
struct DvfsStats {
    uint32_t coreMHz=0, sourceMHz=0, demandMHz=0;
    uint32_t switches=0, errors=0, bursts=0;
} dvfs{};

bool vccDvfsEnabled() {
    int v=__atomic_load_n(&gVccDvfsCached,__ATOMIC_ACQUIRE);
    if (v<0) {
        uint32_t arg=1u;
#ifdef KERNEL
        PE_parse_boot_argn("gk-vcc-dvfs",&arg,sizeof(arg));
#endif
        v=arg!=0u ? 1 : 0;
        __atomic_store_n(&gVccDvfsCached,v,__ATOMIC_RELEASE);
    }
    return v!=0;
}
bool mediaBurstEnabled() {
    int v=__atomic_load_n(&gMediaBurstCached,__ATOMIC_ACQUIRE);
    if (v<0) {
        uint32_t arg=1u;
#ifdef KERNEL
        PE_parse_boot_argn("gk-media-burst",&arg,sizeof(arg));
#endif
        v=arg!=0u ? 1 : 0;
        __atomic_store_n(&gMediaBurstCached,v,__ATOMIC_RELEASE);
    }
    return v!=0;
}
uint64_t nowMs() {
#ifdef KERNEL
    uint64_t ns=0;
    absolutetime_to_nanoseconds(mach_absolute_time(),&ns);
    return ns/1000000ULL;
#else
    return mach_absolute_time()/1000000ULL;
#endif
}
uint32_t computeVideoDemandLocked(uint64_t now) {
    uint64_t total=0;
    for (auto *s:owner.api.sessions) {
        if (!s || s->g1.closing || s->state==QcomIrisDeinit || s->state==QcomIrisError) continue;
        const uint32_t w=s->src_width ? s->src_width : s->dst_width;
        const uint32_t h=s->src_height ? s->src_height : s->dst_height;
        if (!w || !h) continue;
        auto &g=s->g1;
        if (!g.rate_window_ms || now<g.rate_window_ms) {
            g.rate_window_ms=now;
        } else if (now-g.rate_window_ms>=500ULL) {
            const uint64_t elapsed=now-g.rate_window_ms;
            if (g.queued_frames) {
                const uint64_t fps=(uint64_t(g.queued_frames)*1000ULL+elapsed/2ULL)/elapsed;
                g.measured_fps=fps==0u ? 1u : (fps>kVideoMaxFps ? kVideoMaxFps : uint32_t(fps));
            } else {
                g.measured_fps=0u;
            }
            const uint64_t bps=(uint64_t(g.queued_bytes)*1000ULL)/elapsed;
            g.measured_bps=bps>kVideoMaxBytesPerSec ? uint32_t(kVideoMaxBytesPerSec) : uint32_t(bps);
            g.measured_peak_bytes=g.queued_peak_bytes;
            g.queued_frames=g.queued_bytes=g.queued_peak_bytes=0u;
            g.rate_window_ms=now;
            g.rate_measured=true;
        }
        if (g.rate_measured && g.measured_fps==0u && g.queued_frames==0u) {
            g.rate_window_ms=now;
            continue;
        }
        // A saturated total still needs fresh rate windows for later sessions.
        if (total>=kVideoMaxCoreHz) continue;
        SessionDemand d{};
        d.width=w;
        d.height=h;
        d.tenBit=(s->caps[QcomIrisCapBitDepth].value==0xa000au || g.depth==HFI_BITDEPTH_10);
        if (g.rate_measured && g.measured_fps>0u) {
            d.fps=g.measured_fps;
            d.bytesPerSec=g.measured_bps;
            d.peakFrameBytes=g.queued_peak_bytes>g.measured_peak_bytes
                ? g.queued_peak_bytes : g.measured_peak_bytes;
        } else {
            d.fps=0u; // unmeasured / resuming from pause -> conservative kVideoDefaultFps
            d.peakFrameBytes=g.queued_peak_bytes;
        }
        total+=calculateSessionCoreHz(d);
    }
    return total>=kVideoMaxCoreHz ? kVideoMaxCoreHz : uint32_t(total);
}

uint64_t deadline(unsigned ms) {
    uint64_t end=0;
    clock_interval_to_deadline(ms,kMillisecondScale,&end);
    return end;
}
bool sessions() {
    for (auto *s:owner.api.sessions) if (s) return true;
    return false;
}
void abortCore(uint32_t code) {
    if (owner.fault) return;
    owner.fault=code ? code : UINT32_MAX;
    owner.api.state=QcomIrisCoreError;
    __atomic_store_n(&online,false,__ATOMIC_RELEASE);
    for (auto *s:owner.api.sessions) if (s) {
        // The kit reports only the first session error. Preserve a later core fault too.
        s->g1.core_failed=true;
        qcom_iris_session_fail(s,owner.fault);
    }
}
void worker(void *,wait_result_t) {
    thread_set_thread_name(current_thread(),"gaokun-iris");
    bool thermalHold=false;
    const int rc=runtime::cycle(thermalHold);
    IOLockLock(owner.lock);
    owner.result=rc;
    // A hot or incomplete TSENS sample must refuse this open. Only a
    // pre-power refusal with no resources can leave the service available.
    if (thermalHold && rc==kVideoThermalHold && owner.starting && !owner.fault &&
        !owner.running && !owner.winding && !owner.transport && !owner.api.usage &&
        !sessions() && !owner.leases && !owner.maps && !owner.bytes) {
        owner.retryAt=deadline(1000);
    } else if (rc) abortCore(uint32_t(-rc));
    owner.starting=owner.running=owner.winding=false;
    owner.transport=nullptr;
    if (!owner.fault) owner.api.state=QcomIrisCoreDeinit;
    IOLockWakeup(owner.lock,&owner,false);
    IOLockUnlock(owner.lock);
    thread_terminate(current_thread());
}
bool pending(const gen1::iris_core &core) {
    const auto *q=reinterpret_cast<const volatile qcom_iris_queue_table *>(core.q.base)->q_hdr;
    return q[QcomIrisMsgQ].read_idx!=q[QcomIrisMsgQ].write_idx ||
           q[QcomIrisDbgQ].read_idx!=q[QcomIrisDbgQ].write_idx;
}
bool drainMessages(gen1::iris_core &core) {
    auto *p=core.packet;
    const auto intr=qcom_iris_vpu_clear(core.io);
    core.report->irq|=intr;
    if (qcom_iris_vpu_watchdog(intr)) {abortCore(0x30001);return false;}
    for (unsigned j=0;j<64;++j) {
        int n=qcom_iris_queue_read(&core.q,QcomIrisDbgQ,p,sizeof(core.packet));
        if (n<0) {abortCore(0x30002);return false;}
        if (!n) break;
    }
    for (unsigned j=0;j<256;++j) {
        int n=qcom_iris_queue_read(&core.q,QcomIrisMsgQ,p,sizeof(core.packet));
        if (!n) return !pending(core);
        if (n<12 || n>int(sizeof(core.packet)) || (n&3) || uint32_t(n)!=p[0]) {
            abortCore(0x30003);
            return false;
        }
        ++owner.replies;
        if (p[1]==HFI_MSG_EVENT_NOTIFY && n>=20 && p[3]==HFI_EVENT_SYS_ERROR) {
            abortCore(p[4]);
            return false;
        }
        qcom_iris_session *target=nullptr;
        for (auto *s:owner.api.sessions) if (s && s->session_id==p[2]) {target=s;break;}
        if (!target) {++owner.late;continue;}
        if (gk_iris_reply(target,p,unsigned(n)) && target->state!=QcomIrisError)
            qcom_iris_session_fail(target,0x30004);
        if (owner.fault) return false;
    }
    // Recheck a full batch after dropping the lock and adjusting clocks.
    return false;
}

bool releaseLease(Lease **link) {
    auto *l=*link;
    auto &b=l->buffer;
    if (runtime::unmap(b.iova,b.bytes)) return false;
    b.memory->complete(kIODirectionInOut);
    b.memory->release();
    --owner.maps;owner.bytes-=b.bytes;
    *link=l->next;
    IOFreeType(l,Lease);
    return true;
}
int mapLease(IOMemoryDescriptor *mem,uint64_t first,uint64_t end,void *cpu,QcomIrisBuffer *out) {
    if (!mem || !out || !owner.running || owner.fault || end<=first || (first&4095) ||
        end>mem->getLength() || end>UINT64_MAX-4095) return -EINVAL;
    const uint64_t bytes=((end+4095)&~uint64_t(4095))-first;
    if (bytes>kDmaMaskMax-0x25c00000ULL || owner.bytes>kDmaMaskMax-0x25c00000ULL-bytes)
        return -ENOMEM;
    auto *l=IOMallocType(Lease);
    if (!l) return -ENOMEM;
    if (mem->prepare(kIODirectionInOut)!=kIOReturnSuccess) {IOFreeType(l,Lease);return -ENOMEM;}
    // Only our internal allocations are CPU-written through a WC alias.
    // Client planes keep the cache policy and sync used by IrisMedia.
    if (cpu) {
        unsigned checked=0,attr=0;
        if (!gaokun::PinnedDma::verifyPages(static_cast<IOBufferMemoryDescriptor *>(mem),
                                            bytes,0,true,checked,attr)) {
            mem->complete(kIODirectionInOut);
            IOFreeType(l,Lease);
            return -EIO;
        }
        bzero(cpu,bytes);
        __asm__ volatile("dsb sy" ::: "memory");
    }
    mem->retain();
    uint32_t iova=0;
    const int rc=runtime::map(mem,first,end,&iova);
    if (rc && !iova) {
        mem->complete(kIODirectionInOut);
        mem->release();
        IOFreeType(l,Lease);
        return rc;
    }
    l->buffer={mem,iova,first,bytes,cpu,nullptr};
    l->next=owner.leases;
    owner.leases=l;
    ++owner.maps;owner.bytes+=bytes;
    if (rc || !iova || iova>kDmaMaskMax-(bytes-1)) {
        abortCore(0x30005);
        return -EIO;
    }
    *out=l->buffer;
    return 0;
}
} // namespace

namespace gaokun::video::runtime {
bool published() {return __atomic_load_n(&installed,__ATOMIC_ACQUIRE);}
void record(unsigned stage,int result,unsigned verified) {
    if (published()) return;
    if (stage<7 || stage>15) {
        if (result) __atomic_store_n(&mask,0u,__ATOMIC_RELEASE);
        return;
    }
    const unsigned bit=1U<<((stage-7)%3);
    if (result || (stage>=13 && verified!=12)) __atomic_fetch_and(&mask,~bit,__ATOMIC_RELEASE);
    if (!result && stage>=13 && verified==12) __atomic_fetch_or(&mask,bit,__ATOMIC_RELEASE);
}
static int attach(unsigned codecs) {
    if (published()) return -EALREADY;
    if (!(codecs&1)) return -ENXIO;
    if (!owner.lock) owner.lock=IOLockAlloc();
    if (!owner.lock) return -ENOMEM;
    owner.api.num_vpp_pipe=4;
    owner.api.next_session_id=0x100;
    owner.api.state=QcomIrisCoreDeinit;
    offered=codecs;
    __atomic_store_n(&installed,true,__ATOMIC_RELEASE);
    __atomic_store_n(&online,true,__ATOMIC_RELEASE);
    if (vt_paravirt_attach()) {
        __atomic_store_n(&online,false,__ATOMIC_RELEASE);
        return -EIO;
    }
    return 0;
}
int publish() { return attach(qualified()); }
int publishAtBoot(bool vp9) {
    // H.264, HEVC Main and Main10 were validated for this exact firmware.
    // Never set diagnostic bits on behalf of the automatic path.
    return attach(vp9 ? 31u : 7u); // Bits 3/4: VP9 Profile 0 / Profile 2.
}
int pump(gen1::iris_core &core, const VideoShutdown *clocks) {
    IOLockLock(owner.lock);
    owner.api.state=QcomIrisCoreInit;
    owner.transport=&core;
    owner.result=0;
    owner.running=true; owner.starting=false;
    ++owner.cycles;
    IOLockWakeup(owner.lock,&owner,false);
    VideoClockGovernor gov{};
    gov.enabled=vccDvfsEnabled();
    const uint32_t initSrcHz=(clocks && clocks->run.cc.mvs0_hz) ? clocks->run.cc.mvs0_hz : kVideoDefaultSourceHz;
    const uint32_t initDiv=(clocks && clocks->run.cc.mvs0_div) ? clocks->run.cc.mvs0_div : 3u;
    gov.reset(initSrcHz);
    bool clocksDisabled=false;
    __atomic_store_n(&dvfs.sourceMHz,initSrcHz/1000000u,__ATOMIC_RELEASE);
    __atomic_store_n(&dvfs.coreMHz,(initSrcHz/initDiv)/1000000u,__ATOMIC_RELEASE);
    uint64_t idle=0;
    bool more=false;
    while (!owner.fault) {
        if (owner.api.usage || sessions() || owner.leases) idle=0;
        else if (!idle) idle=deadline(QCOM_IRIS_AUTOSUSPEND_MS);
        else if (mach_absolute_time()>=idle) break;
        const uint64_t tMs=nowMs();
        const uint32_t demandHz=computeVideoDemandLocked(tMs);
        __atomic_store_n(&dvfs.demandMHz,demandHz/1000000u,__ATOMIC_RELEASE);
        const uint32_t targetHz=gov.step(tMs,demandHz);
        const bool needRate=clocks && !clocksDisabled && gov.enabled &&
                            clocks->run.cc.configured && clocks->run.cc.controller_on &&
                            targetHz!=clocks->run.cc.mvs0_hz;
        IOLockUnlock(owner.lock);
        // Single-writer VideoCC scaling runs outside owner.lock on the sole
        // gaokun-iris thread that owns clocks->io and clocks->run.
        if (needRate) {
            if (clocks->run.setRate(clocks->io,targetHz)) {
                const uint32_t div=clocks->run.cc.mvs0_div ? clocks->run.cc.mvs0_div : 3u;
                __atomic_store_n(&dvfs.sourceMHz,targetHz/1000000u,__ATOMIC_RELEASE);
                __atomic_store_n(&dvfs.coreMHz,(targetHz/div)/1000000u,__ATOMIC_RELEASE);
                __atomic_fetch_add(&dvfs.switches,1u,__ATOMIC_RELAXED);
            } else {
                clocksDisabled=true;
                __atomic_fetch_add(&dvfs.errors,1u,__ATOMIC_RELAXED);
                if (clocks->run.cc.failed_step!=Sm8550VideoStepRate) {
                    IOLockLock(owner.lock);
                    abortCore(0x30007);
                    break;
                }
            }
        }
        // A full batch can share one IRQ. Look for a tail posted during
        // unlock/scaling before deciding whether to yield or wait for IRQ.
        if (more) more=pending(core);
        if (more) IOSleep(1);
        const bool irq=!more && core.waitIrq(100);
        IOLockLock(owner.lock);
        if (owner.fault) break;
        if (irq) ++core.report->dec.wakeups;
        // As in waitMessage(), recheck the producer index on timeout.
        if (irq || more || pending(core)) more=!drainMessages(core);
    }
    __atomic_store_n(&dvfs.coreMHz,0u,__ATOMIC_RELEASE);
    __atomic_store_n(&dvfs.sourceMHz,0u,__ATOMIC_RELEASE);
    __atomic_store_n(&dvfs.demandMHz,0u,__ATOMIC_RELEASE);
    owner.transport=nullptr;
    owner.winding=true; owner.running=false;
    const bool ok=!owner.fault;
    IOLockUnlock(owner.lock);
    return ok ? 0 : -EIO;
}
bool reclaim() {
    if (!owner.lock) return true;
    IOLockLock(owner.lock);
    bool ok=!owner.running;
    while (ok && owner.leases) ok=releaseLease(&owner.leases);
    IOLockUnlock(owner.lock);
    return ok;
}
} // namespace gaokun::video::runtime

extern "C" bool gaokun_iris_vp9_enabled() {
    return __atomic_load_n(&online,__ATOMIC_ACQUIRE) && (offered&24u)==24u;
}
extern "C" bool gaokun_iris_hevc_enabled() {
    return __atomic_load_n(&online,__ATOMIC_ACQUIRE) && (offered&6)==6;
}
extern "C" void gk_iris_quarantine(qcom_iris_session *,uint32_t code) {abortCore(code);}
bool QcomIrisDeviceReady() {return __atomic_load_n(&online,__ATOMIC_ACQUIRE);}
IOLock *QcomIrisDeviceLock() {return owner.lock;}
qcom_iris_core *QcomIrisDeviceCore() {return &owner.api;}
extern "C" int qcom_iris_core_init(qcom_iris_core *c) {
    return c==&owner.api && owner.running && !owner.fault ? 0 : -EIO;
}
extern "C" int qcom_iris_core_get(qcom_iris_core *c) {
    if (c!=&owner.api || !QcomIrisDeviceReady()) return -ENODEV;
    uint64_t until=deadline(5000);
    while (!owner.running && !owner.fault) {
        const auto now=mach_absolute_time();
        if (now<owner.retryAt) return -EAGAIN;
        if (now>=until) return -ETIMEDOUT;
        if (!owner.starting && !owner.winding) {
            thread_t t{};
            owner.retryAt=0;
            owner.starting=true;
            if (kernel_thread_start(worker,nullptr,&t)!=KERN_SUCCESS) {
                owner.starting=false;return -ENOMEM;
            }
            thread_deallocate(t);
            gk_iris_notify_media_burst();
        }
        IOLockSleepDeadline(owner.lock,&owner,until,THREAD_UNINT);
    }
    if (!owner.running || owner.fault) return -EIO;
    ++c->usage;
    return 0;
}
extern "C" void qcom_iris_core_put(qcom_iris_core *c) {
    if (c==&owner.api && c->usage) --c->usage;
}
int QcomIrisDeviceSend(const void *message,uint32_t size) {
    if (!owner.transport || !owner.running || owner.fault || !message ||
        size<12 || size>QCOM_IRIS_CORE_PKT_SIZE || (size&3)) return -EIO;
    return gaokun::video::gen1::iris_hfi_queue_cmd_write_locked(owner.transport,message,size);
}
int QcomIrisDeviceAllocate(uint64_t bytes,QcomIrisBuffer *out) {
    if (!out || !bytes || bytes>kDmaMaskMax-0x25c00000ULL) return -EINVAL;
    *out={};
    bytes=(bytes+PAGE_SIZE-1)&~uint64_t(PAGE_SIZE-1);
    const auto flags=IOOptionBits(kIODirectionInOut)|kIOMemoryMapperNone|IOOptionBits(kIOMapWriteCombineCache);
    auto *m=IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task,flags,bytes,PAGE_SIZE);
    if (!m) return -ENOMEM;
    void *base=m->getBytesNoCopy();
    if (!base) {m->release();return -ENOMEM;}
    const int rc=mapLease(m,0,bytes,base,out);
    m->release();
    return rc;
}
int QcomIrisDeviceMap(IOMemoryDescriptor *m,uint64_t offset,uint64_t length,QcomIrisBuffer *out) {
    if (!m || !out || !length || offset>m->getLength() || length>m->getLength()-offset) return -EINVAL;
    *out={};
    // Map only full granules contained in the retained descriptor.
    if (offset+length>UINT64_MAX-4095 || ((offset+length+4095)&~uint64_t(4095))>m->getLength())
        return -EINVAL;
    return mapLease(m,offset&~uint64_t(4095),offset+length,nullptr,out);
}
void QcomIrisDeviceRelease(QcomIrisBuffer *b) {
    if (!b || !b->memory) return;
    if (!owner.fault) {
        Lease **link=&owner.leases;
        while (*link && ((*link)->buffer.iova!=b->iova || (*link)->buffer.memory!=b->memory))
            link=&(*link)->next;
        if (!*link || !releaseLease(link)) abortCore(0x30006);
    }
    *b={};
}
#include "IrisDeviceInternals.inc"
extern "C" void gk_iris_notify_media_burst(void) {
    if (!mediaBurstEnabled()) return;
    __atomic_fetch_add(&dvfs.bursts,1u,__ATOMIC_RELAXED);
    gaokun_perf_notify_media_burst(180u);
    gaokun_dcvs_notify_submit();
}
extern "C" int gaokun_video_dvfs_read(char *out,size_t cap) {
    if (!out || !cap) return 0;
    const int n=snprintf(out,cap,
        "GK3VDVFS en=%u burst=%u mhz=%u src=%u req=%u sw=%u err=%u bursts=%u",
        unsigned(vccDvfsEnabled()),unsigned(mediaBurstEnabled()),
        __atomic_load_n(&dvfs.coreMHz,__ATOMIC_ACQUIRE),
        __atomic_load_n(&dvfs.sourceMHz,__ATOMIC_ACQUIRE),
        __atomic_load_n(&dvfs.demandMHz,__ATOMIC_ACQUIRE),
        __atomic_load_n(&dvfs.switches,__ATOMIC_RELAXED),
        __atomic_load_n(&dvfs.errors,__ATOMIC_RELAXED),
        __atomic_load_n(&dvfs.bursts,__ATOMIC_RELAXED));
    return n>0 && size_t(n)<cap ? n+1 : 0;
}
extern "C" int gaokun_vt_info_read(char *out,size_t cap) {
    if (!out || !cap) return 0;
    if (gaokun::video::runtime::published()) {
        IOLockLock(owner.lock);
        const int n=snprintf(out,cap,
            "GK3VT up=%u mask=%x state=%u runs=%u errno=%d fault=%x maps=%u bytes=%llu rx=%u late=%u "
            "pv=%u opens=%u messages=%u sessions=%u/%u in=%u out=%u pic=%u queued=%u errors=%u hosterr=%u sessionerr=%u "
            "dropped=%u skipped=%u hoststage=%u/%d dbufcancel=%u",
            unsigned(QcomIrisDeviceReady()),offered,owner.running ? 1u : owner.starting ? 2u : owner.winding ? 3u : 0u,
            owner.cycles,owner.result,owner.fault,
            owner.maps,(unsigned long long)owner.bytes,owner.replies,owner.late,vt_paravirt_stage,
            __atomic_load_n(&vt_paravirt_opens,__ATOMIC_RELAXED),
            __atomic_load_n(&vt_paravirt_messages,__ATOMIC_RELAXED),
            iris_media_stats[0],iris_media_stats[1],iris_media_stats[9],
            __atomic_load_n(&vt_host_frames_out,__ATOMIC_RELAXED),iris_media_stats[11],iris_media_stats[10],
            iris_media_stats[12],__atomic_load_n(&vt_host_errors,__ATOMIC_RELAXED),iris_media_stats[4],
            __atomic_load_n(&vt_host_frames_dropped,__ATOMIC_RELAXED),
            __atomic_load_n(&vt_host_frames_skipped,__ATOMIC_RELAXED),
            __atomic_load_n(&vt_host_error_stage,__ATOMIC_RELAXED),
            __atomic_load_n(&vt_host_error_value,__ATOMIC_RELAXED),
            __atomic_load_n(&vt_host_dbuf_cancelled,__ATOMIC_RELAXED));
        IOLockUnlock(owner.lock);
        return n>0 && size_t(n)<cap ? n+1 : 0;
    }
    const int n=snprintf(out,cap,"GK3VT off, verified mask=%x",qualified());
    return n>0 && size_t(n)<cap ? n+1 : 0;
}
