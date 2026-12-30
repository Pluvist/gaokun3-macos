// SPDX-License-Identifier: BSD-2-Clause-Patent
// Gaokun3 (SC8280XP) Video Codec power and read-only probes (default OFF).
// gk-vt=1 + gk-vfw=1 opts an Iris VT build into automatic bring-up.
// gaokun-video=1 remains a separate read-only diagnostic.
//   1 = strictly read-only prerequisite-gated snapshot of GCC video clocks,
//       SC8280XP VIDEOCC, Iris VPU2 wrapper, and apps_smmu SID 0x2a00/0x2a02.
#include <IOKit/IOLib.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <sys/errno.h>
#include <string.h>

#include "GaokunReadBus.h"
#include "GaokunUsb.h"
#include "GaokunVideoPower.h"
#include "GaokunVideoDma.h"
#include "GaokunMediaRoutes.h"
#include "GaokunVideoSurvey.h"

#if GK3_IRIS_VT
#include "iris/GaokunIrisRuntime.h"
#include <kern/thread.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
extern "C" unsigned gaokun_tsens_ext_temperatures(int *);
extern "C" uint32_t gaokun_video_pressure_level(void);
#include <kern/task.h>
#endif
namespace {

char gVideoRow[gaokun::video::kStatusBytes] = "GK3VID off (write kern.gaokun_video_probe=1)";
// Published with the status under gVideoBusy. Never put an actual TTBR in the journal.
uint64_t gVideoTtbr = 0;
bool gVideoTtbrValid = false;
bool gVideoBusy = false;
#if GK3_IRIS_VT
unsigned gVerifiedPictures=0;
bool gBootChecked=false, gManualPower=false;
int gBootStatus=0;
uint64_t gBootRetryAt=0;
#endif
bool gVideoProbed = false;

} // namespace


extern "C" int gaokun_video_supply(void);
extern "C" unsigned gaokun_gpuss_temperature(int *);
extern "C" int gaokun_video_power_now(unsigned);

namespace {
using namespace gaokun::video;
struct VideoWindows {
    gkusb::Window gcc, vcc;
    bool failed = false;
    gkusb::Window &bus(sm8550_video_cc_window w) { return w == Sm8550VideoGcc ? gcc : vcc; }
    static uint32_t read(void *ctx, sm8550_video_cc_window w, uint32_t off) {
        auto &self = *static_cast<VideoWindows *>(ctx);
        const auto value = self.bus(w).read(off);
        if (value == UINT32_MAX) self.failed = true;
        return value;
    }
    static void write(void *ctx, sm8550_video_cc_window w, uint32_t off, uint32_t val) {
        auto &self = *static_cast<VideoWindows *>(ctx);
        auto &win = self.bus(w);
        if (!win.ptr || (off & 3u) || off >= win.length || val == UINT32_MAX || self.failed) {
            self.failed = true;
            return;
        }
        win.ptr[off / 4] = val;
        __asm__ volatile("dsb sy" ::: "memory");
    }
    static void delay(void *, unsigned us) { IODelay(us); }
};

// The manual sequence starts with stage 2, opening the two critical
// GCC branches. Stage 3 runs one VPU2 power cycle. Stage 4 exercises
// the UC mapping while the processor is held in reset. 5 and 6 require
// successful teardown of the previous stage in the same boot.
int testClocks(unsigned stage, bool startup=false, bool *thermalHold=nullptr) {
    static bool uncertain;
    static unsigned proven = 3;
    if (uncertain) return -1;
    // Each codec fixture depends on the two-session proof, never on
    // another bitstream. Never repower an active decoder without a domain.
    static bool streamed;
    // Stage 6 includes the same domain checks and firmware handshake as
    // stages 4 and 5. Enter it directly only from the one-shot boot worker.
    if (startup ? (stage!=6 || streamed) :
        ((stage>=7 ? proven<6 : stage>proven+1) || (stage==3 && streamed))) return -2;
    VideoWindows win;
    sm8550_video_cc_io io{&win,VideoWindows::read,VideoWindows::write,VideoWindows::delay};
    ClockRun trial{};
    gaokun::ReadBus smmuBus;
    SmmuAudit smmu{};
    Snapshot snap{};
    DmaReport dma{};
    FirmwareSurvey survey{};
    gVideoTtbrValid = false;
    gaokun::MediaLease routes(gaokun::mediaRoutes);
    auditSmmu(smmuBus, smmu);
    int temp=0;
    unsigned valid=0;
    int videoTemp=gaokun::thermal::kInvalidDeciC;
    uint32_t pressure=UINT32_MAX;
    const auto capture = [&]() {
        gaokun::ReadBus gccBus, vccBus, irisBus;
        captureSnapshot(gccBus, vccBus, irisBus, snap,
                        trial.cc.controller_on && trial.cc.hardware_on && !win.failed);
    };
    int result = [&]() -> int {
        if (!firmwareRoute(smmu)) return -101;
        valid=gaokun_gpuss_temperature(&temp);
        // The GPUSS poll above also refreshed TSENS2[8] (the VPU).
        // Read its cached value without issuing any additional MMIO.
        bool service=false;
#if GK3_IRIS_VT
        service=startup || stage==runtime::serviceStage;
        if (service) {
            int ext[gaokun::thermal::kExtCount]{};
            constexpr unsigned channel=gaokun::thermal::kExtVideo;
            if (gaokun_tsens_ext_temperatures(ext)&(1u<<channel)) videoTemp=ext[channel];
            pressure=gaokun_video_pressure_level();
        }
#endif
        if (!canStartVideo(valid,temp,service,videoTemp,pressure)) {
            if (thermalHold) *thermalHold=true;
            return kVideoThermalHold;
        }
        // Refuse unsupported firmware probes before rail votes, clocks or DMA.
        uint32_t child = 0;
        if (stage>=5 && PE_parse_boot_argn("gk-vfw",&child,sizeof(child)) && child>1) return -195;
        if ((startup || stage>=7) && child!=1) return -224;
        if (const int rc = preflightBoot(stage,dma.boot,child==1)) return rc;
        auto supply = gaokun_video_supply();
        if (supply) return supply;
        if (!win.gcc.open(kGccVideoPagePa,kGccVideoPageSize)) return -103;
        if (!trial.prepare(io) || win.failed) return -104;
        if (!win.vcc.open(kVideoccBasePa,kVideoccSize,stage == 2)) return -105;
        if (!trial.inspect(io) || win.failed) return -106;
        capture();
        if (!snap.videoccRead || (snap.vccMvs0cGdscr & kGdscPwrOn) ||
            (snap.vccMvs0Gdscr & kGdscPwrOn) || (snap.vccPll0Mode & 1)) return -107;
        if (stage == 2) return 0;
        auto powerOn = [&]() -> int {
            const bool on = trial.start(io);
            capture();
            if (!on || win.failed) return -108;
            if (!snap.irisRead || !snap.irisHwVersion || snap.irisHwVersion == UINT32_MAX ||
                !gdscPowered(snap.vccMvs0Gdscr) || !cbcrRunning(snap.vccMvs0Cbcr)) return -109;
            if (stage == 3 || stage == 4 || dma.boot.separate) {
                // A failed context audit must stop the power-up here.
                gaokun::ReadBus gr, context, wrapper;
                if (const int rc = survey.read(stage>=4 ? 4 : 3,snap,smmu,gr,context,wrapper)) return rc;
                if (dma.boot.separate && !survey.idleForChild(smmu)) return -196;
            }
            if (stage >= 4) {
                if (snap.irisSciacmdArg0 || snap.irisIntrStatus || snap.irisHwVersion!=0x60100608 ||
                    snap.irisCorePwrStat!=2) return -113;
            }
            return 0;
        };
        if (stage==3) return powerOn();
        if (stage>=7) streamed=true;
        return testDma(routes,stage,smmu,dma,{trial,io},{&powerOn,[](void *f) {
            return (*static_cast<decltype(powerOn) *>(f))();
        }});
    }();
    if (!dma.boot.canRelease() || !trial.finish(io) || win.failed || dma.pinned) uncertain = true;
    if (uncertain && thermalHold) *thermalHold=false;
    if (!result && uncertain) result = -110;
    if (startup && !result && (!trial.restored || !readyForVideoHost(dma))) result=-269;
    if (!result && stage>proven) proven = stage;
#if GK3_IRIS_VT
    gVerifiedPictures=dma.boot.verified;
#endif
    int n = formatStatus(snap,smmu,stage,gVideoRow,sizeof(gVideoRow));
    if (n <= 0) return -111;
    auto &s = trial.cc;
    const auto &b = dma.boot;
    int m = snprintf(gVideoRow+n,sizeof(gVideoRow)-size_t(n),
        " result=%d tsens=%x/%d vpu_dC=%d mtpl=%u step=%u val=%x div=%x/%x cfg=%x op=%x user=%x off=%u"
        " phase=%u mmu=%u streams=%u slots=%u/%x tbl=%u ctl=%x cfsr=%x cbar=%x/%x t2=%x gf=%x sid=%x early=%x fp=%x res=%u rel=%u pin=%u"
        " tcr=%x mair=%x/%x routes=%x/%x wc=%u/%x api=%x/%x"
        " boot=%u pas=%x/%x low=%u scm=%x/%x stop=%x/%x live=%u noc=%d hwoff=%u lpi=%x/%x/%x status=%x intr=%x cmd=%x pos=%u/%u msg=%x err=%x rx=%u dbg=%u dec=%u sessions=%u child=%u/%u/%u fwfsr=%x leaves=%u back=%u hold=%u image=%s",
        result,valid,temp,videoTemp,pressure,s.failed_step,s.failed_value,trial.divC,trial.div,trial.cfg,
        trial.pllOp,trial.pllUser,unsigned(trial.restored && !win.failed),
        dma.phase,dma.mmu,dma.streams,dma.slots,dma.unused,dma.tables,dma.ctl,dma.fsr,dma.attr,dma.attr2,
        dma.tcr2,dma.gfsr,dma.sid,dma.early,dma.faultPage,unsigned(dma.reserved),unsigned(dma.released),unsigned(dma.pinned),
        dma.tcr,dma.mair,dma.mair1,dma.slot0,dma.slot1,dma.checked,dma.cache,b.caps,b.queryErrors,
        b.phase,b.support0,b.support1,b.dma32,b.scm0,b.scm1,b.stop0,b.stop1,unsigned(b.live),b.noc,
        unsigned(b.hwOff),b.aonLpi,b.cpuLpi,b.debugLpi,b.status,b.irq,b.cmd,b.read,b.written,b.msg,
        b.error,b.replies,b.debug,b.sessions,b.sessions,unsigned(b.separate),b.fwPhase,b.fwResult,
        b.fwFault,b.fwLeaves,unsigned(b.restored),unsigned(b.retained),b.version);
    if (m <= 0 || size_t(n)+size_t(m)>=sizeof(gVideoRow)) return -112;
    if (stage>=7) {
        const auto &d=b.dec;
        const auto cursor=size_t(n)+size_t(m);
        const int add=snprintf(gVideoRow+cursor,sizeof(gVideoRow)-cursor,
            " int206=%u/%u/%u alloc=%x drc=%u min=%u dim=%ux%u depth=%x prop=%x"
            " in=%u out=%u pic=%u dpb=%u flags=%x filled=%u eos=%u stream=%u tag=%u"
            " herr=%x sum=%08x exact=%u pts=%llu last=%x copy=%u matches=%x missed=%u q=%u/%u end=%x/%x pc=%u hwmode=%x verified=%u rebind=%u fwdiag=%u/%x/%x/%x/%u",
            d.irqs,d.wakeups,d.waits,d.allocated,d.changes,d.fwMin,d.width,d.height,d.bitDepth,d.property,
            d.in,d.out,d.pic,d.references,d.flags,d.filled,d.eos,d.stream,d.tag,d.code,d.digest,
            unsigned(d.matched),(unsigned long long)d.pts,d.last,d.copied,d.matches,d.timeout,d.qrd,d.qwr,d.ctl,d.line,d.pc,d.mode,b.verified,d.rebound,
            b.debugEnabled,b.debugType,b.debugHints,b.sfrHints,b.debugInvalid);
        if (add<=0 || cursor+size_t(add)>=sizeof(gVideoRow)) return -112;
        n+=add;
    }
    const int extra = survey.format(gVideoRow+n+m,sizeof(gVideoRow)-size_t(n+m),smmu);
    if (extra < 0) return -114;
    gVideoTtbr = survey.ttbr;
    gVideoTtbrValid = survey.contextRead;
#if GK3_IRIS_VT
    // Normal app open/close cycles must not emit probe telemetry on
    // every autosuspend. Keep the most recent row in the sysctl.
    if (startup || stage==runtime::serviceStage) {
        int verbose=0;
        if (!PE_parse_boot_argn("gaokun-verbose",&verbose,sizeof(verbose)) || verbose!=1) return result;
    }
#endif
    IOLog("%s\n",gVideoRow);
    return result;
}
}

extern "C" int gaokun_video_power_now(unsigned stage) {
    if ((stage < 2 || stage > 16) ||
        __atomic_exchange_n(&gVideoBusy,true,__ATOMIC_ACQUIRE)) return -1;
    int result=-1;
#if GK3_IRIS_VT
    using namespace gaokun::video;
    gManualPower=true;
    if (stage==16) result=runtime::publish();
    else if (!runtime::published()) {
        result=testClocks(stage);
        runtime::record(stage,result,result ? 0 : gVerifiedPictures);
    }
#else
    if (stage<16) result=testClocks(stage);
#endif
    __atomic_store_n(&gVideoBusy,false,__ATOMIC_RELEASE);
    return result;
}

#if GK3_IRIS_VT
// UniXNU-tb710fu 4c507c15, Tb710fuIrisVideo.cpp probeWorker and
// tb710fu_iris33_trigger. Keep platform setup off the session thread.
namespace {
void bootWorker(void *, wait_result_t) {
    thread_set_thread_name(current_thread(),"gaokun-iris-init");
    int rc=-EBUSY;
    bool thermalHold=false;
    // Readers briefly hold this guard. Never retry a hardware transaction.
    for (unsigned i=0;i<100;++i) {
        if (__atomic_exchange_n(&gVideoBusy,true,__ATOMIC_ACQUIRE)) {
            IOSleep(1);
            continue;
        }
        if (!gManualPower && !runtime::published()) {
            rc=testClocks(6,true,&thermalHold);
            unsigned vp9=0;
            if (!rc) rc=runtime::publishAtBoot(PE_parse_boot_argn("gk-vp9",&vp9,sizeof(vp9)) && vp9==1);
        }
        __atomic_store_n(&gVideoBusy,false,__ATOMIC_RELEASE);
        break;
    }
    __atomic_store_n(&gBootStatus,rc ? rc : 2,__ATOMIC_RELEASE);
    // Re-arm only a pre-power refusal. No firmware or DMA work has started.
    // The existing desktop tick performs the next check after the cooldown.
    if (thermalHold && rc==kVideoThermalHold) {
        uint64_t until=0;
        clock_interval_to_deadline(5000,kMillisecondScale,&until);
        __atomic_store_n(&gBootRetryAt,until,__ATOMIC_RELEASE);
        __atomic_store_n(&gBootChecked,false,__ATOMIC_RELEASE);
    }
    thread_terminate(current_thread());
}
}
extern "C" int gaokun_vt_boot_read(void);
extern "C" int gaokun_vt_boot_read(void) {
    return __atomic_load_n(&gBootStatus,__ATOMIC_ACQUIRE);
}
extern "C" void gaokun_vt_boot_start(void);
extern "C" void gaokun_vt_boot_start(void) {
    if (__atomic_load_n(&gBootChecked,__ATOMIC_ACQUIRE)) return;
    if (mach_absolute_time()<__atomic_load_n(&gBootRetryAt,__ATOMIC_ACQUIRE)) return;
    if (__atomic_exchange_n(&gBootChecked,true,__ATOMIC_ACQ_REL)) return;
    unsigned enabled=0, child=0;
    if (!PE_parse_boot_argn("gk-vt",&enabled,sizeof(enabled)) || !enabled) return;
    if (enabled!=1 || !PE_parse_boot_argn("gk-vfw",&child,sizeof(child)) || child!=1) {
        __atomic_store_n(&gBootStatus,-EINVAL,__ATOMIC_RELEASE);
        return;
    }
    __atomic_store_n(&gBootStatus,1,__ATOMIC_RELEASE);
    thread_t worker=nullptr;
    if (kernel_thread_start(bootWorker,nullptr,&worker)==KERN_SUCCESS)
        thread_deallocate(worker);
    else __atomic_store_n(&gBootStatus,-EAGAIN,__ATOMIC_RELEASE);
}

int gaokun::video::runtime::cycle(bool &thermalHold) {
    thermalHold=false;
    // An app may open while class publication is still returning. An
    // unrelated read-only snapshot also holds this lock for a short time.
    unsigned tries=0;
    while (__atomic_exchange_n(&gVideoBusy,true,__ATOMIC_ACQUIRE)) {
        if (++tries>=1000) return -1;
        IOSleep(1);
    }
    int rc=testClocks(serviceStage,false,&thermalHold);
    __atomic_store_n(&gVideoBusy,false,__ATOMIC_RELEASE);
    return rc;
}
#endif

extern "C" void gaokun_video_probe(void);
extern "C" int gaokun_video_probe_now(unsigned stage);
extern "C" int gaokun_video_info_read(char *, size_t, int);

extern "C" int gaokun_video_probe_now(unsigned stage) {
    if (stage != 1u || __atomic_exchange_n(&gVideoBusy, true, __ATOMIC_ACQUIRE)) return -1;
    gVideoTtbrValid = false;
    gaokun::ReadBus gccBus, vccBus, irisBus, smmuBus;
    gaokun::video::Snapshot snap{};
    gaokun::video::SmmuAudit smmu{};
    gaokun::video::captureSnapshot(gccBus, vccBus, irisBus, snap);
    gaokun::video::auditSmmu(smmuBus, smmu);
    int n = gaokun::video::formatStatus(snap, smmu, stage, gVideoRow, sizeof(gVideoRow));
    if (n && smmu.ok) {
        const size_t left=sizeof(gVideoRow)-size_t(n);
        const int len=snprintf(gVideoRow+n,left," mpassign=%d",gaokun::video::queryAssignSupport());
        if (len<=0 || size_t(len)>=left) n=0;
    }
    if (n) IOLog("%s\n", gVideoRow);
    __atomic_store_n(&gVideoBusy, false, __ATOMIC_RELEASE);
    return n ? 0 : -1;
}

extern "C" void gaokun_video_probe(void) {
    if (__atomic_exchange_n(&gVideoProbed, true, __ATOMIC_RELAXED)) return;

    uint32_t stage = 0u;
    if (!PE_parse_boot_argn("gaokun-video", &stage, sizeof(stage)) || stage == 0u) {
        return;
    }
    (void)gaokun_video_probe_now(stage);
}

extern "C" int gaokun_video_info_read(char *out, size_t cap, int privileged) {
    if (!out || !cap || __atomic_exchange_n(&gVideoBusy, true, __ATOMIC_ACQUIRE)) return 0;
    size_t n = strnlen(gVideoRow, sizeof(gVideoRow) - 1u);
    if (n && n < cap) {
        memcpy(out, gVideoRow, n + 1u);
        if (privileged && gVideoTtbrValid) {
            int count = snprintf(out+n,cap-n," fttbr0=%llx",(unsigned long long)gVideoTtbr);
            n = count > 0 && size_t(count) < cap-n ? n+size_t(count) : 0;
        }
    }
    __atomic_store_n(&gVideoBusy, false, __ATOMIC_RELEASE);
    return n && n < cap ? static_cast<int>(n + 1u) : 0;
}
