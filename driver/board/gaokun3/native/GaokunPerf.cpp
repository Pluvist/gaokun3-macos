// SPDX-License-Identifier: BSD-2-Clause-Patent
// SC8280XP EPSS. Adapted from Gaokun3-UniXNU's GaokunCpuFreq.cpp, with
// p12 OPP bounds, TSENS-v2 gating and separate L3 and CPU policies.
#include "GaokunBootArgs.h"
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <mach/host_info.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include "GaokunTouchStats.h"
#include "GaokunCpu8.h"
#include "GaokunEpss.h"
#include "GaokunEpssPolicy.h"
#include "GaokunPmPolicy.h"
#include "GaokunThermalMap.h"

extern "C" {
void gaokun_perf_start(void);
void gaokun_input_activity(void);
void gaokun_perf_set_panel_off(bool);
void gaokun_perf_set_low_power(bool);
void gaokun_perf_notify_media_burst(unsigned);
void gaokun_frame_timing(uint64_t,uint64_t,uint64_t);
void gaokun_perf_sample(char (*)[96]);
unsigned gaokun_cpu_temperatures(int outDeciC[10]);
unsigned gaokun_tsens_ext_temperatures(int outDeciC[8]);
bool gaokun_tsens_snapshot_raw(gaokun::thermal::TsensRaw46 *out);
void gaokun_tsens_set_skin(int deciC,bool valid);
void gaokun_tsens_poll_all(void);
bool gaokun_perf_power_telemetry(uint32_t *eKHz,uint32_t *pKHz,uint32_t *l3KHz,
                                 uint32_t *eBusyPermille,uint32_t *pBusyPermille);
__attribute__((weak)) unsigned gaokun_dcvs_thermal_state(unsigned *level,unsigned *tempDeciC) {
    if (level) *level=0u;
    if (tempDeciC) *tempDeciC=0u;
    return 0u;
}
__attribute__((weak)) unsigned gaokun_dcvs_take_thermal_state(unsigned *level,unsigned *tempDeciC) {
    return gaokun_dcvs_thermal_state(level,tempDeciC);
}
__attribute__((weak)) bool gaokun_cpu_usage_mach(int,uint64_t *,uint64_t *) {
    return false;
}
__attribute__((weak)) void gaokun_sched_set_pcluster_throttled(bool) {}
#if GK3_MAIN
unsigned gaokun_gpuss_temperature(int *);
unsigned gaokun_gpuss_temperature_cached(int *, int *);
unsigned gaokun_gpuss_temperature_stats(int *, int *);
int gaokun_cpu8_online(void);
void gaokun_dcvs_notify_input(void);
void gaokun_dcvs_set_panel_off(bool);
#endif
host_t host_self(void);
kern_return_t host_statistics(host_t,host_flavor_t,host_info_t,mach_msg_type_number_t *);
extern volatile uint32_t native_legacy_swap_accepted_count;
extern volatile uint32_t gk_ws_jit_seen;
}

namespace {
// Keep volatile on the shared counter, never on the returned scalar (C++23).
template<class T> auto load(const T &n) {return __atomic_load_n(&n,__ATOMIC_ACQUIRE);}
template<class T> void store(T &n,T value) {__atomic_store_n(&n,value,__ATOMIC_RELEASE);}
uint64_t toUs(uint64_t ticks) {
    uint64_t ns=0;
    absolutetime_to_nanoseconds(ticks,&ns);
    return ns/1000;
}
uint32_t policyUs(uint64_t ticks) {
    // A long idle gap must not wrap to a plausible 120 Hz interval.
    const uint64_t us=toUs(ticks);
    return us>UINT32_MAX?UINT32_MAX:uint32_t(us);
}
bool recent(uint64_t now,uint64_t stamp,uint64_t windowMs) {
    // Producers can publish between reading the clock and sampling the sequence.
    const uint64_t age=now-stamp;
    return age>UINT64_MAX/2 || toUs(age)<windowMs*1000u;
}
uint64_t lastInput,pendingInput,frameCount,mediaBoostUntilMs;
// A longer fast-ramp hold must not revive stale input or join disconnected taps.
constexpr uint64_t kInputFreshMs=gkepss::kLegacyInputBoostHoldMs;
// GaokunScanout has one serial display copy path. Publish the other slot
// only after the timing, sums and input association all describe that frame.
// A preempted producer leaves the previous slot readable. Atomic fields and
// the second count check also cover a reader delayed across slot reuse.
// Keep the newest sample in each deadline class. A 120 Hz overrun can
// outrank a longer 60 Hz frame, and the classes can expire independently.
struct FrameDemand {
    uint64_t seq,done;
    uint32_t costUs,gapUs;
};
FrameDemand readDemand(const FrameDemand &d) {
    return {load(d.seq),load(d.done),load(d.costUs),load(d.gapUs)};
}
void publishDemand(FrameDemand &d,const FrameDemand &value) {
    store(d.seq,value.seq);
    store(d.done,value.done);
    store(d.costUs,value.costUs);
    store(d.gapUs,value.gapUs);
}
// One atomic snapshot distinguishes consecutive visible intervals even if
// the worker missed both edges. Zero denotes the initial, unbounded interval.
// Unblank stamps are elapsed ticks plus one, so raw counter wrap is harmless.
constexpr uint64_t kPanelOff=UINT64_MAX;
uint64_t panelWindow;
uint32_t unblankSwaps;
struct Frame {
    uint64_t done,gap,flush,copy,flushSum,copySum,inputWindows,inputGap;
    uint64_t window;
    uint32_t runLength;
    FrameDemand over,target;
};
Frame frames[2]{};
// Unsigned distance selects (previous,n], including sequence wrap. The
// worker advances previous once per sample; a wait recheck never consumes.
const FrameDemand *pendingDemand(const Frame &f,uint64_t previous,uint64_t n,uint64_t now) {
    if (n-previous<=1u) return nullptr;
    auto fresh=[=](const FrameDemand &d) {
        return d.costUs && n-d.seq<n-previous && recent(now,d.done,gkepss::kQuietFrameIdleMs);
    };
    if (fresh(f.over)) return &f.over;
    return fresh(f.target)?&f.target:nullptr;
}
uint64_t readFrame(Frame &out,uint64_t previous,bool totals=false) {
    for (;;) {
        const uint64_t n=load(frameCount);
        if (!totals && n==previous) return n;
        const Frame &f=frames[n&1u];
        out.done=load(f.done);
        out.window=load(f.window);
        out.runLength=load(f.runLength);
        out.gap=(totals || out.runLength>1u)?load(f.gap):0u;
        out.flush=load(f.flush);
        out.copy=load(f.copy);
        if (!totals && n-previous>1u) {
            out.over=readDemand(f.over);
            out.target=readDemand(f.target);
        }
        if (totals) {
            out.flushSum=load(f.flushSum);
            out.copySum=load(f.copySum);
            out.inputWindows=load(f.inputWindows);
            out.inputGap=load(f.inputGap);
        }
        if (n==load(frameCount)) return n;
        // Never delay a thermal poll. Leave the new frame for the wait
        // recheck or next tick. Only the diagnostic reader retries.
        if (!totals) return previous;
    }
}
uint32_t mode,temperature,requested[2],observed[2],cacheKHz,perCpu;
constexpr uint32_t kWakeWork=1u,kWakeInput=2u;
uint32_t inputSeq,epssWakeArmed,epssWakePending,epssWakes,epssSwitches,epssPolicyMode,lowPowerState,workWakeMask;
// Subtract in tick space before scaling. Scaling absolute timestamps first
// can strand an outstanding boost across counter wrap. A media notification
// or an unblank can establish the origin before the worker starts.
uint64_t clockOrigin;
uint64_t policyOrigin() {
    uint64_t base=load(clockOrigin);
    if (!base) {
        uint64_t start=mach_absolute_time();
        if (!start) start=UINT64_MAX; // reserve zero, at most one tick earlier
        if (__atomic_compare_exchange_n(&clockOrigin,&base,start,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE))
            return start;
    }
    return base;
}
uint32_t perfPowerReady,clusterBusyPermille[2];
constexpr uint64_t kMaxThermalSampleAgeMs=10000ULL;
int32_t tsensSkinDeciC;
uint32_t tsensSkinValid;
uint64_t tsensSkinUpdatedTicks;
int16_t rawT0[gaokun::thermal::kTsens0Channels];
int16_t rawT1[gaokun::thermal::kTsens1Channels];
int16_t rawT2[gaokun::thermal::kTsens2Channels];
int16_t rawT3[gaokun::thermal::kTsens3Channels];
uint32_t rawM0,rawM1,rawM2,rawM3;
uint64_t raw01UpdatedTicks,raw23UpdatedTicks;
#if GK3_MAIN
int32_t gpussPeakDeciC,gpussAvgDeciC;
uint32_t gpussMask;
uint64_t gpussUpdatedTicks;
#endif
uint64_t nowMs() {
    const uint64_t origin=policyOrigin();
    return toUs(mach_absolute_time()-origin)/1000u;
}
void wakeEpss() {
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    if (__atomic_load_n(&epssWakeArmed,__ATOMIC_ACQUIRE)) {
        if (!__atomic_exchange_n(&epssWakePending,1u,__ATOMIC_ACQ_REL))
            thread_wakeup(event_t(&epssWakePending));
    }
}
void sleepOrWake(unsigned ms,bool allowEarly,uint32_t expectedInput,uint64_t expectedFrame,
                 bool expectedPanelOff,uint64_t expectedMedia,bool expectedLowPower) {
    if (!allowEarly) {
        IOSleep(ms);
        return;
    }
    auto wakeNeeded=[=]() -> bool {
        const bool curOff=load(panelWindow)==kPanelOff;
        if (curOff!=expectedPanelOff) return true;
        if ((load(lowPowerState)!=0u)!=expectedLowPower) return true;
        const uint32_t mask=load(workWakeMask);
        if (!curOff && mask) {
            if ((mask&kWakeInput) && load(inputSeq)!=expectedInput) return true;
            // A burst can begin after sampling but before epssWakeArmed is set.
            const uint64_t media=load(mediaBoostUntilMs);
            if (media!=expectedMedia && media>nowMs()) return true;
            Frame f;
            const uint64_t n=readFrame(f,expectedFrame);
            if (n!=expectedFrame && f.window!=kPanelOff && f.window==load(panelWindow) &&
                (gkepss::Governor::isHeavyFrame(policyUs(f.flush+f.copy),policyUs(f.gap)) ||
                 (n-expectedFrame>1u && pendingDemand(f,expectedFrame,n,mach_absolute_time()))))
                return true;
        }
        return __atomic_load_n(&epssWakePending,__ATOMIC_ACQUIRE)!=0u;
    };
    __atomic_store_n(&epssWakePending,0u,__ATOMIC_RELEASE);
    __atomic_store_n(&epssWakeArmed,1u,__ATOMIC_RELEASE);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    if (wakeNeeded()) {
        __atomic_store_n(&epssWakeArmed,0u,__ATOMIC_RELEASE);
        __atomic_fetch_add(&epssWakes,1u,__ATOMIC_RELAXED);
        return;
    }
    if (assert_wait_timeout(event_t(&epssWakePending),THREAD_UNINT,ms,kMillisecondScale)==THREAD_WAITING) {
        if (wakeNeeded()) {
            clear_wait(current_thread(),THREAD_AWAKENED);
            __atomic_store_n(&epssWakeArmed,0u,__ATOMIC_RELEASE);
            __atomic_fetch_add(&epssWakes,1u,__ATOMIC_RELAXED);
            return;
        }
        const wait_result_t wr=thread_block(THREAD_CONTINUE_NULL);
        __atomic_store_n(&epssWakeArmed,0u,__ATOMIC_RELEASE);
        if (wr==THREAD_AWAKENED) __atomic_fetch_add(&epssWakes,1u,__ATOMIC_RELAXED);
        return;
    }
    __atomic_store_n(&epssWakeArmed,0u,__ATOMIC_RELEASE);
}
// Only the EPSS worker owns this bit. Do not trust cpus=8 or the ADT:
// the firmware can still decline CPU_ON. The shared-domain vote is unchanged.
bool cpu8Online;
struct Region {
    IOMemoryMap *map;
    volatile uint32_t *base;
    bool init(unsigned pa,unsigned bytes,bool readOnly=false) {
        auto *desc=IODeviceMemory::withRange(pa,bytes);
        if (!desc) return false;
        map=desc->map(kIOMapAnywhere|kIOMapInhibitCache|(readOnly?kIOMapReadOnly:0));
        desc->release();
        if (!map || map->getPhysicalAddress()!=pa || map->getLength()!=bytes) return false;
        if (readOnly && (!(map->getMapOptions()&kIOMapReadOnly) ||
            (map->getMapOptions()&kIOMapCacheMask)!=kIOMapInhibitCache)) return false;
        base=reinterpret_cast<volatile uint32_t *>(map->getVirtualAddress());
        return base!=nullptr;
    }
    uint32_t read(unsigned off) const {
        uint32_t value=base[off/4];
        __asm__ volatile("dsb ld" ::: "memory");
        return value;
    }
    bool vote(unsigned off,unsigned index) const {
        if (read(off)==index) return true;
        base[off/4]=index;
        __asm__ volatile("dsb sy" ::: "memory");
        return read(off)==index;
    }
};
// One mapping of the containing native page, never alias the 4 KiB domains.
Region epss{},sensors{},sensors1{};
// Read freshness-gated 46-channel atomic TSENS snapshot without touching MMIO.
// Each bank stores valid decoded int16_t values BEFORE publishing its mask bit (RELEASE),
// and never overwrites valid slots with invalid sentinels — eliminating cross-thread
// clobbering and torn -32768 reads between gaokun-epss, gaokun-dcvs, and gaokun-session.
bool thermalFresh(uint64_t now,uint64_t updated) {
    // Retain the inclusive 10 s boundary, even for a sample at tick zero.
    // A writer may publish just after a reader sampled the clock.
    const uint64_t age=now-updated;
    return age>UINT64_MAX/2 || toUs(age)/1000u<=kMaxThermalSampleAgeMs;
}
gaokun::thermal::TsensRaw46 readRawSnapshot(uint64_t now) {
    gaokun::thermal::TsensRaw46 raw{};
    // The EPSS worker publishes both masks before the timestamp. Acquire
    // it first so a new timestamp cannot revive an old, invalid B probe.
    const uint64_t updated01=load(raw01UpdatedTicks);
    const uint32_t m0=load(rawM0);
    const uint32_t m1=load(rawM1);
    const bool f01=(m0 || m1) && thermalFresh(now,updated01);
    const uint32_t m2=load(rawM2);
    const uint32_t m3=load(rawM3);
    const bool f23=(m2 || m3) && thermalFresh(now,load(raw23UpdatedTicks));
    raw.m0=f01?m0:0u;
    raw.m1=f01?m1:0u;
    raw.m2=f23?m2:0u;
    raw.m3=f23?m3:0u;
    for (unsigned i=0;i<gaokun::thermal::kTsens0Channels;++i) raw.t0[i]=load(rawT0[i]);
    for (unsigned i=0;i<gaokun::thermal::kTsens1Channels;++i) raw.t1[i]=load(rawT1[i]);
    for (unsigned i=0;i<gaokun::thermal::kTsens2Channels;++i) raw.t2[i]=load(rawT2[i]);
    for (unsigned i=0;i<gaokun::thermal::kTsens3Channels;++i) raw.t3[i]=load(rawT3[i]);
    return raw;
}
gaokun::thermal::ThermalZones readAggregatedZones() {
    const uint64_t now=mach_absolute_time();
    const gaokun::thermal::TsensRaw46 raw=readRawSnapshot(now);
    const bool skinValid=load(tsensSkinValid)!=0u;
    const bool skinOk=skinValid && thermalFresh(now,load(tsensSkinUpdatedTicks));
    const int32_t skinVal=load(tsensSkinDeciC);
    return gaokun::thermal::aggregateZones(raw,skinVal,skinOk);
}
struct Domain : gkepss::Table {
    bool set(unsigned n) const {
        if (n>=count || !level[n]) return false;
        for (unsigned i=0;i<lanes;++i) {
            if (!gk8_lane(base,i,cpu8Online)) continue;
            if (!epss.vote(base+(base?0x320+4*i:0x90),n)) return false;
        }
        return true;
    }
    void restore() const {
        for (unsigned i=0;i<lanes;++i) {
            if (!gk8_lane(base,i,cpu8Online)) continue;
            (void)epss.vote(base+(base?0x320+4*i:0x90),original[i]);
        }
    }
};
Domain little{},big{},l3{};
// Early input/frame wakes still run the thermal and frame loops immediately.
// Do not read all CPUs faster than the regular poll, except across blank/unblank.
struct CpuLoad {
    gkepss::CpuSampler sampler{};
    uint64_t lastReadMs=UINT64_MAX,lastWindowMs=0;
    bool wasOff=false;

    uint32_t sample(uint64_t tMs,unsigned intervalMs,bool off) {
        // A pre-blank window must not arm standby, or a standby window
        // request Burst on unblank. Invalidate even if this read fails.
        if (off!=wasOff || tMs-lastWindowMs>=gkepss::kLoadBoostHoldMs) sampler={};
        // Use the current cadence so a quiet-to-active wake immediately
        // shortens the next sampling interval.
        if (lastReadMs!=UINT64_MAX && tMs-lastReadMs<intervalMs && off==wasOff)
            return sampler.lastBusyPermille;
        lastReadMs=tMs;
        wasOff=off;
        host_cpu_load_info_data_t info{};
        mach_msg_type_number_t count=HOST_CPU_LOAD_INFO_COUNT;
        if (host_statistics(host_self(),HOST_CPU_LOAD_INFO,reinterpret_cast<host_info_t>(&info),&count)==KERN_SUCCESS &&
            count==HOST_CPU_LOAD_INFO_COUNT) {
            const bool first=!sampler.initialized;
            const auto prev=sampler.prev;
            sampler.update({info.cpu_ticks[CPU_STATE_USER],info.cpu_ticks[CPU_STATE_SYSTEM],
                            info.cpu_ticks[CPU_STATE_IDLE],info.cpu_ticks[CPU_STATE_NICE]});
            // Only a baseline or a completed tick window renews the estimate.
            // A stalled counter or repeated errors must not hold Burst forever.
            const auto &cur=sampler.prev;
            if (first || cur.user!=prev.user || cur.sys!=prev.sys || cur.idle!=prev.idle || cur.nice!=prev.nice)
                lastWindowMs=tMs;
        }
        return sampler.lastBusyPermille;
    }
};
bool apply(const gkepss::GearTarget &t) {
    // Preserve the firmware's L3 floor. Raise L3 before changing the
    // domains, and lower our own request only after both CPUs acknowledge.
    const unsigned next=t.lSlot>l3.original[0]?t.lSlot:l3.original[0];
    const unsigned old=epss.read(0x90);
    if (old>=l3.count || (next>old && !l3.set(next))) return false;
    if (!little.set(t.eSlot) || !big.set(t.pSlot)) return false;
    if (next<old && !l3.set(next)) return false;
    store(requested[0],t.eKHz);
    store(requested[1],t.pKHz);
    store(cacheKHz,l3.level[next]);
    return true;
}
void run(void *,wait_result_t) {
    thread_set_thread_name(current_thread(),"gaokun-epss");
    unsigned retry=0;
#if GK3_MAIN
    GK_BOOT_ARG("gke",&retry,sizeof(retry));
#endif
    gkepss::Discovery discovery{};
    const bool mapped=epss.init(0x18590000,0x4000) && sensors.init(0x0c263000,0x200,true);
    // Optional read-only tsens1 TM mapping (0x0c265000, never SROT at 0x0c264000).
    // Fail-open when unavailable so host tests and single-bank boots stay unaffected.
    const bool mapped1=mapped && sensors1.init(gaokun::thermal::kTsens1TmBase,gaokun::thermal::kTsensTmMapBytes,true);
    bool ready=mapped && discovery.probe(epss,little,big,l3,retry==1,[](unsigned ms){IOSleep(ms);});
    unsigned totalTries=discovery.tries;
    // On SC8280XP, EPSS domain 2 (P-cluster) enables only once PSCI brings up
    // the first big core (CPU 4); if gaokun-epss starts while GK3SMP is still
    // bringing up secondary cores, wait up to 5 s (50 x 100 ms) for Enable.
    for (unsigned extra=0; mapped && !ready && discovery.failure==gkepss::Enable && extra<50u; ++extra) {
        IOSleep(100u);
        ready=discovery.probe(epss,little,big,l3,false,[](unsigned ms){IOSleep(ms);});
        totalTries+=discovery.tries;
    }
    if(retry==1 || totalTries>1u)IOLog("GK3EPSS: probe=%u tries=%u domain=%u reason=%u row=%u\n",
        unsigned(ready),totalTries,discovery.block,discovery.failure,discovery.where);
    if (!ready) {
        store(mode,8u);
        IOLog("GK3EPSS: unusable registers/LUT counts=%u/%u/%u\n",little.count,big.count,l3.count);
        thread_terminate(current_thread());
        return;
    }
    store(perCpu,(little.lanes==4?1u:0u)|(big.lanes==4?2u:0u));
    gkepss::PerfLadder ladder{};
    if (!ladder.build(little,big,l3)) {
        store(mode,9u);
        IOLog("GK3EPSS: unable to build 6-gear ladder counts=%u/%u/%u\n",little.count,big.count,l3.count);
        thread_terminate(current_thread());
        return;
    }
    unsigned fastRampArg=1u;
    GK_BOOT_ARG("gk-epss-fast",&fastRampArg,sizeof(fastRampArg));
    const bool fastRamp=(fastRampArg!=0u);
    IOLog("GK3EPSS: original kHz=%u/%u L3=%u per-core=%x G0=%u/%u G3=%u/%u G4=%u/%u G5=%u/%u fast=%u sboost=%u@%u/%u@%u\n",
        little.level[little.original[0]],big.level[big.original[0]],l3.level[l3.original[0]],load(perCpu),
        ladder.gear[0].eKHz,ladder.gear[0].pKHz,ladder.gear[3].eKHz,ladder.gear[3].pKHz,
        ladder.gear[4].eKHz,ladder.gear[4].pKHz,ladder.gear[5].eKHz,ladder.gear[5].pKHz,
        fastRamp?1u:0u,little.singleBoostKHz,little.singleBoostSlot,big.singleBoostKHz,big.singleBoostSlot);
    bool changed=false;
    unsigned selectedE=UINT32_MAX,selectedP=UINT32_MAX,selectedL=UINT32_MAX;
    const bool staticPin=(load(epssPolicyMode)==2u);
    unsigned splitArg=1u;
    PE_parse_boot_argn("gkfq-split",&splitArg,sizeof(splitArg));
    const bool splitWanted=(splitArg!=0u);
    gkepss::Governor gov{};
    gov.fastInteractiveRamp=fastRamp;
    CpuLoad cpuLoad{};
    uint32_t prevInput=load(inputSeq),policyInput=prevInput;
    gkepss::ClusterBusySampler clusterSampler{};
    bool clusterPanelOff=false;
    uint64_t prevRawFrames=load(frameCount);
    uint64_t prevWindow=load(panelWindow);
    uint32_t prevSwaps=load(native_legacy_swap_accepted_count);
    const uint64_t origin=policyOrigin();
    uint64_t nextPropMs=0;
    bool publishPending=false;
    bool pThrottledState=false;
    uint32_t hotProbes1=0u; // Optional B probes that have not confirmed cooling.
    for (;;) {
#if GK3_MAIN
        if (!cpu8Online && gaokun_cpu8_online()) {
            cpu8Online=true;
            cpuLoad.sampler={}; // Start a new aggregate window at the next scheduled read.
            clusterSampler={};
            selectedE=selectedP=selectedL=UINT32_MAX; // reapply even if the target rate didn't change
            IOLog("GK3C8: epss=1 lanes=%u\n",little.lanes);
        }
#endif
        const uint64_t now=mach_absolute_time();
        const uint64_t tMs=toUs(now-origin)/1000u;
        // Use one status read (plus configured VALID retries) for both the
        // governor and telemetry. All nine A probes remain mandatory.
        unsigned temp=0u;
        bool primaryOk=true,missingHotProbe=false;
        {
            const unsigned tries=(retry==1)?3u:1u;
            uint32_t m0=0u,m1=0u;
            for (unsigned i=0;i<gaokun::thermal::kTsens0Channels;++i) {
                uint32_t v=0;
                for (unsigned n=0;n<tries;++n) {
                    v=sensors.read(gaokun::thermal::kTsensStatusBase+4u*i);
                    if (v==UINT32_MAX || (v&gaokun::thermal::kTsensValidBit)) break;
                }
                if (i>=1u && i<=9u && !gkepss::includeCpuStatus(v,temp)) primaryOk=false;
                int16_t dC=0;
                if (!gaokun::thermal::decodeTsensStatus(v,dC)) continue;
                store(rawT0[i],dC);
                m0|=1u<<i;
            }
            if (!temp) primaryOk=false;
            if (mapped1) {
                uint32_t usable1=0u;
                for (unsigned i=0;i<gaokun::thermal::kTsens1Channels;++i) {
                    uint32_t v=0;
                    for (unsigned n=0;n<tries;++n) {
                        v=sensors1.read(gaokun::thermal::kTsensStatusBase+4u*i);
                        if (v==UINT32_MAX || (v&gaokun::thermal::kTsensValidBit)) break;
                    }
                    int16_t dC=0;
                    if (!gaokun::thermal::decodeTsensStatus(v,dC)) continue;
                    // Match aggregateZones: only CPU/CPUSS probes 1..9.
                    // An absent optional probe is harmless until it runs hot.
                    // A lost hot probe cannot release the cap via its cooler twin.
                    if (i>=1u && i<=9u && dC>0) {
                        const uint32_t bit=1u<<i;
                        if (unsigned(dC)>=gkepss::kThermCap4Enter) hotProbes1|=bit;
                        if (unsigned(dC)<=gkepss::kThermCap4Exit) hotProbes1&=~bit;
                        if (gkepss::includeCpuStatus(v,temp)) usable1|=bit;
                    }
                    store(rawT1[i],dC);
                    m1|=1u<<i;
                }
                missingHotProbe=(hotProbes1 & ~usable1)!=0u;
            }
            // Do not renew the previous B mask while its new scan is pending.
            store(rawM0,m0);
            store(rawM1,m1);
            store(raw01UpdatedTicks,now);
        }
        if (!primaryOk || missingHotProbe) {
            // Keep a simultaneous spike on another valid CPU probe. Do not
            // report a partial temperature or use it to lift a prior limit.
            gov.observeThermalPeak(temp);
            temp=0u;
        }
        store(temperature,temp);
        for (unsigned i=0;i<2;++i) {
            const unsigned v=epss.read(4096*(i+1)+0x20);
            store(observed[i],v==UINT32_MAX?0u:(v&255)*19200u);
        }
        // Consume delayed events for the wait handshake, but don't restart
        // input or frame boosts after their policy windows have elapsed.
        const uint32_t curInput=load(inputSeq);
        if (curInput!=prevInput && recent(now,load(lastInput),kInputFreshMs))
            policyInput=curInput;
        prevInput=curInput;
        Frame frame;
        const uint64_t rawFrameSeq=readFrame(frame,prevRawFrames);
        unsigned gpuLevel=0u,gpuTemp=0u;
        // Only EPSS consumes the interval peak. Diagnostic reads leave it intact.
        const unsigned gpuPeak=gaokun_dcvs_take_thermal_state(&gpuLevel,&gpuTemp);
        const uint64_t window=load(panelWindow);
        const bool panelOff=window==kPanelOff;
        // Legacy swaps have no individual timestamps. Start counting at
        // unblank even when the worker never sampled the intervening blank.
        if (!panelOff && window!=prevWindow) prevSwaps=load(unblankSwaps);
        prevWindow=window;
        const uint32_t swaps=load(native_legacy_swap_accepted_count);
        // A blank/unblank can replace the baseline or split the swap delta
        // after the window read. Discard that mixed sample without retrying.
        // Keep prevWindow at the first read so the next poll rebases.
        const bool stableWindow=window==load(panelWindow);
        // A legacy counter wrap/reset must not swallow a measured present.
        const bool freshTiming=stableWindow && rawFrameSeq!=prevRawFrames && !panelOff && frame.window==window &&
                               recent(now,frame.done,gkepss::kQuietFrameIdleMs);
        // Only the contiguous visible suffix can bootstrap an unmeasured
        // stream. Sub-microsecond copies round down to zero policy cost.
        const uint64_t delta=rawFrameSeq-prevRawFrames;
        const uint32_t measured=freshTiming?(delta>frame.runLength?frame.runLength:uint32_t(delta)):0u;
        const uint32_t frameDelta=measured+(stableWindow && swaps>=prevSwaps?swaps-prevSwaps:0u);
        const FrameDemand *peak=freshTiming?pendingDemand(frame,prevRawFrames,rawFrameSeq,now):nullptr;
        // An older overrun can outrank a newer target. Reuse the producer's
        // classification from this same snapshot, including sequence wrap.
        const auto tail=!peak || peak->seq==rawFrameSeq ? gkepss::FrameTail::None :
            (frame.target.costUs && frame.target.seq==rawFrameSeq ?
             gkepss::FrameTail::Target : gkepss::FrameTail::SubTarget);
        prevRawFrames=rawFrameSeq;
        prevSwaps=swaps;
        // Round once, just as the producer and the wait recheck do.
        const uint32_t costUs=peak?peak->costUs:(freshTiming?policyUs(frame.flush+frame.copy):0u);
        // Keep GPU thermal yield tied to the latest actual flush.
        const uint32_t flushUs=freshTiming?policyUs(frame.flush):0u;
        const uint32_t gapUs=peak?peak->gapUs:(freshTiming?policyUs(frame.gap):0u);
        gkepss::ClusterBusySample cSample{};
        if (splitWanted) {
            // Never carry a pre-blank load window into standby or vice versa.
            if (clusterPanelOff!=panelOff) clusterSampler={};
            clusterPanelOff=panelOff;
            uint64_t busyArr[gkepss::kMaxLogicalCpus]{};
            uint64_t idleArr[gkepss::kMaxLogicalCpus]{};
            uint8_t validMask=0;
            for (unsigned c=0;c<gkepss::kMaxLogicalCpus;++c) {
                if (gaokun_cpu_usage_mach(int(c),&busyArr[c],&idleArr[c]))
                    validMask|=uint8_t(1u<<c);
            }
            cSample=clusterSampler.update(busyArr,idleArr,validMask,tMs);
        }
        const bool splitActive=cSample.valid;
        if (splitActive) cpuLoad={}; // Rebase HOST_CPU_LOAD_INFO on fallback.
        const uint32_t curBusy=splitActive?cSample.totalAvgPermille:
            cpuLoad.sample(tMs,gov.pollIntervalMs(staticPin,panelOff),panelOff);
        store(clusterBusyPermille[0],splitActive?cSample.eAvgPermille:curBusy);
        store(clusterBusyPermille[1],splitActive?cSample.pAvgPermille:curBusy);
        store(perfPowerReady,1u);
        const uint64_t mediaUntil=load(mediaBoostUntilMs);
        const gkepss::Sample sample{
            tMs,temp,policyInput,frameDelta,curBusy,panelOff,staticPin,
            costUs,flushUs,gapUs,gpuTemp,gpuLevel,
            load(observed[1]),load(requested[1]),tMs<mediaUntil,
            !splitActive && curBusy?uint32_t(tMs-cpuLoad.lastWindowMs):0u,gpuPeak,
            splitActive,cSample.fresh,cSample.eAvgPermille,cSample.eMaxCorePermille,
            cSample.pAvgPermille,cSample.pMaxCorePermille,
            load(observed[0]),tail
        };
        const gkepss::Decision dec=gov.step(sample);
        if (dec.pClusterThrottled!=pThrottledState) {
            pThrottledState=dec.pClusterThrottled;
            gaokun_sched_set_pcluster_throttled(pThrottledState);
        }
        const bool rawLowPower=load(lowPowerState)!=0u;
        const bool lowPower=!staticPin && rawLowPower;
        const unsigned effTier=gaokun::pm::clampGearForLowPower(dec.tier,lowPower,gkepss::kNormalGear);
        const unsigned effE=gaokun::pm::clampGearForLowPower(dec.eTier,lowPower,gkepss::kNormalGear);
        const unsigned effP=gaokun::pm::clampGearForLowPower(dec.pTier,lowPower,gkepss::kNormalGear);
        const unsigned effL=gaokun::pm::clampGearForLowPower(dec.lTier,lowPower,gkepss::kNormalGear);
        const bool allowEarly=gov.allowEarlyWake(staticPin,panelOff);
        // An E-only load must not suppress a touch wake on an idle P cluster.
        const unsigned cap=gaokun::pm::clampGearForLowPower(dec.thermalCap,lowPower,gkepss::kNormalGear);
        // At the ceiling only a panel or low-power transition needs an early wake.
        // Keep regular TSENS polls, and allow heavy flushes to release GPU yield.
        uint32_t mask=0;
        if (allowEarly && !panelOff && effP<cap) {
            mask=kWakeWork;
            // At the GPU yield ceiling, repeated touch during an active
            // input hold cannot raise the tier. Consume it at the regular
            // 20 ms poll. Keep the first input and heavy-frame wakes.
            if (!dec.gpuYield || effP!=gkepss::kNormalGear || !gkepss::Governor::before(tMs,gov.inputUntilMs))
                mask|=kWakeInput;
        }
        store(workWakeMask,mask);
        bool switched=false;
        // A valid primary bank permits the first vote, including a forced G0 for B.
        if ((effE!=selectedE || effP!=selectedP || effL!=selectedL) && (primaryOk || changed)) {
            const gkepss::GearTarget target{
                ladder.gear[effE].eSlot,ladder.gear[effP].pSlot,ladder.gear[effL].lSlot,
                ladder.gear[effE].eKHz,ladder.gear[effP].pKHz,ladder.gear[effL].lKHz
            };
            if (!apply(target)) {
                little.restore(); big.restore(); l3.restore();
                if (pThrottledState) {
                    pThrottledState=false;
                    gaokun_sched_set_pcluster_throttled(false);
                }
                store(mode,10u);
                IOLog("GK3EPSS: vote readback failed, restored previous requests\n");
                break;
            }
            changed=true;
            switched=true;
            selectedE=effE;
            selectedP=effP;
            selectedL=effL;
            __atomic_fetch_add(&epssSwitches,1u,__ATOMIC_RELAXED);
            // Publish on the next tick once EPSS hardware updates observed[0..1].
            publishPending=true;
        }
        store(mode,dec.mode);
        if (!switched && (publishPending || tMs>=nextPropMs)) {
            publishPending=false;
            nextPropMs=tMs+2000ULL;
            if (auto *plat=IOService::getPlatform()) {
                char info[256];
                snprintf(info,sizeof info,
                         "mode=%u tier=%u ep=%u/%u cap=%u yld=%u lmh=%u pth=%u req=%u/%u obs=%u/%u L3=%u temp=%u/%u busy=%u epb=%u/%u off=%u lpm=%u sw=%u wakes=%u fast=%u sb=%u@%u",
                         dec.mode,effTier,effE,effP,dec.thermalCap,dec.gpuYield?1u:0u,dec.lmhLimited?1u:0u,
                         dec.pClusterThrottled?1u:0u,
                         load(requested[0]),load(requested[1]),
                         load(observed[0]),load(observed[1]),load(cacheKHz),
                         temp,gpuTemp,curBusy,cSample.eAvgPermille,cSample.pMaxCorePermille,
                         panelOff?1u:0u,lowPower?1u:0u,load(epssSwitches),load(epssWakes),
                         fastRamp?1u:0u,big.singleBoostKHz,big.singleBoostSlot);
                if (auto *s=OSString::withCString(info)) {
                    plat->setProperty("GaokunEpss",s);
                    s->release();
                }
            }
        }
        // A lost hot B probe forces G0, but on-screen recovery must still
        // be checked at the normal active cadence, not the quiet 50 ms.
        const unsigned pollMs=missingHotProbe && !staticPin && !panelOff ?
            20u : gov.pollIntervalMs(staticPin,panelOff);
        sleepOrWake(pollMs,allowEarly,curInput,rawFrameSeq,
                    panelOff,mediaUntil,rawLowPower);
    }
    thread_terminate(current_thread());
}
}
#if GK3_MAIN
// TSENS2/3 share a native 16 KiB page (0x0c250000, +0x1000 tsens2 11ch, +0x2000 tsens3 5ch).
// Map the TM page once read-only (thread-safe one-time init). No SROT or IRQ writes.
extern "C" unsigned gaokun_gpuss_temperature(int *peak) {
    if (peak) *peak=0;
    static Region tm{};
    static uint32_t initState; // 0=uninit, 1=initializing, 2=done
    uint32_t expected=0u;
    if (__atomic_compare_exchange_n(&initState,&expected,1u,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE)) {
        (void)tm.init(gaokun::thermal::kTsens23TmBase,gaokun::thermal::kTsens23MapBytes,true);
        store(initState,2u);
    } else if (load(initState)!=2u) {
        return 0u;
    }
    if (!tm.base) return 0u;
    unsigned mask=0;
    int localPeak=0;
    int64_t sum=0;
    unsigned count=0;
    uint32_t m2=0u,m3=0u;
    // Linux sc8280xp.dtsi: tsens2 (0..10: aoss2, gpuss0..3, pcie1, ddrss1, audio, video, nsp0/1-1)
    // and tsens3 (0..4: aoss3, gpuss4..7). Fail-closed on VALID (bit 21).
    for (unsigned id=0;id<gaokun::thermal::kTsens2Channels;++id) {
        uint32_t status=UINT32_MAX;
        for (unsigned attempt=0;attempt<5;++attempt) {
            status=tm.read(0x1000u+gaokun::thermal::kTsensStatusBase+id*4u);
            if (status==UINT32_MAX || (status&gaokun::thermal::kTsensValidBit)) break;
        }
        int16_t deciC=0;
        if (!gaokun::thermal::decodeTsensStatus(status,deciC)) continue;
        store(rawT2[id],deciC);
        m2|=1u<<id;
        if (id>=1u && id<=4u) {
            if (!mask || deciC>localPeak) localPeak=deciC;
            sum+=deciC;
            ++count;
            mask|=1u<<(id-1u);
        }
    }
    for (unsigned id=0;id<gaokun::thermal::kTsens3Channels;++id) {
        uint32_t status=UINT32_MAX;
        for (unsigned attempt=0;attempt<5;++attempt) {
            status=tm.read(0x2000u+gaokun::thermal::kTsensStatusBase+id*4u);
            if (status==UINT32_MAX || (status&gaokun::thermal::kTsensValidBit)) break;
        }
        int16_t deciC=0;
        if (!gaokun::thermal::decodeTsensStatus(status,deciC)) continue;
        store(rawT3[id],deciC);
        m3|=1u<<id;
        if (id>=1u && id<=4u) {
            if (!mask || deciC>localPeak) localPeak=deciC;
            sum+=deciC;
            ++count;
            mask|=1u<<(4u+id-1u);
        }
    }
    const uint64_t pollTicks=mach_absolute_time();
    store(raw23UpdatedTicks,pollTicks);
    store(rawM2,m2);
    store(rawM3,m3);
    if (mask && count) {
        if (peak) *peak=localPeak;
        store(gpussPeakDeciC,int32_t(localPeak));
        store(gpussAvgDeciC,int32_t(sum/int64_t(count)));
        store(gpussUpdatedTicks,pollTicks);
        store(gpussMask,mask);
    } else {
        store(gpussMask,0u);
    }
    return mask;
}
// Strictly cache-only, zero-MMIO reader for AppleSMC / sysctl / post-poll callers.
extern "C" unsigned gaokun_gpuss_temperature_cached(int *peakDeciC, int *avgDeciC) {
    if (peakDeciC) *peakDeciC=0;
    if (avgDeciC) *avgDeciC=0;
    const unsigned mask=load(gpussMask);
    if (!mask) return 0u;
    if (!thermalFresh(mach_absolute_time(),load(gpussUpdatedTicks))) return 0u;
    if (peakDeciC) *peakDeciC=load(gpussPeakDeciC);
    if (avgDeciC) *avgDeciC=load(gpussAvgDeciC);
    return mask;
}
extern "C" unsigned gaokun_gpuss_temperature_stats(int *peakDeciC, int *avgDeciC) {
    unsigned mask=gaokun_gpuss_temperature_cached(peakDeciC,avgDeciC);
    if (!mask) {
        int pk=0;
        mask=gaokun_gpuss_temperature(&pk);
        if (!mask) return 0u;
        if (peakDeciC) *peakDeciC=load(gpussPeakDeciC);
        if (avgDeciC) *avgDeciC=load(gpussAvgDeciC);
    }
    return mask;
}
extern "C" void gaokun_tsens_poll_all(void) {
    int pk=0;
    (void)gaokun_gpuss_temperature(&pk);
}
#else
extern "C" void gaokun_tsens_poll_all(void) {}
#endif
extern "C" unsigned gaokun_cpu_temperatures(int outDeciC[10]) {
    const auto z=readAggregatedZones();
    if (outDeciC) {
        for (unsigned i=0;i<10u;++i) outDeciC[i]=z.cpu10[i];
    }
    return z.cpu10Mask;
}
extern "C" unsigned gaokun_tsens_ext_temperatures(int outDeciC[8]) {
    const auto z=readAggregatedZones();
    if (outDeciC) {
        for (unsigned i=0;i<gaokun::thermal::kExtCount;++i) outDeciC[i]=z.ext[i];
    }
    return z.extMask;
}
extern "C" bool gaokun_tsens_snapshot_raw(gaokun::thermal::TsensRaw46 *out) {
    if (!out) return false;
    *out=readRawSnapshot(mach_absolute_time());
    return (out->m0 | out->m1 | out->m2 | out->m3)!=0u;
}
extern "C" void gaokun_tsens_set_skin(int deciC,bool valid) {
    if (valid) {
        store(tsensSkinDeciC,int32_t(deciC));
        store(tsensSkinUpdatedTicks,mach_absolute_time());
        store(tsensSkinValid,1u);
    } else {
        store(tsensSkinValid,0u);
    }
}
extern "C" bool gaokun_perf_power_telemetry(uint32_t *eKHz,uint32_t *pKHz,uint32_t *l3KHz,
                                            uint32_t *eBusyPermille,uint32_t *pBusyPermille) {
    if (!load(perfPowerReady)) return false;
    const uint32_t ek=load(observed[0])?load(observed[0]):load(requested[0]);
    const uint32_t pk=load(observed[1])?load(observed[1]):load(requested[1]);
    if (eKHz) *eKHz=ek;
    if (pKHz) *pKHz=pk;
    if (l3KHz) *l3KHz=load(cacheKHz);
    if (eBusyPermille) *eBusyPermille=load(clusterBusyPermille[0]);
    if (pBusyPermille) *pBusyPermille=load(clusterBusyPermille[1]);
    return true;
}
extern "C" void gaokun_perf_start(void) {
    unsigned enable=0;
    if (!PE_parse_boot_argn("gaokun3-cpufreq",&enable,sizeof(enable)))
        GK_BOOT_ARG("gkfq",&enable,sizeof(enable));
    if (enable!=1 && enable!=2) return;
    store(epssPolicyMode,enable);
    thread_t t=nullptr;
    if (kernel_thread_start(run,nullptr,&t)==KERN_SUCCESS) thread_deallocate(t);
}
extern "C" void gaokun_perf_set_panel_off(bool off) {
    uint64_t prior=load(panelWindow);
    if ((prior==kPanelOff)!=off) {
        uint64_t next=kPanelOff;
        if (!off) {
            const uint64_t origin=policyOrigin();
            next=mach_absolute_time()-origin+1u;
            store(unblankSwaps,load(native_legacy_swap_accepted_count));
        }
        if (__atomic_compare_exchange_n(&panelWindow,&prior,next,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE))
            wakeEpss();
    }
#if GK3_MAIN
    gaokun_dcvs_set_panel_off(off);
#endif
}
extern "C" void gaokun_perf_set_low_power(bool enabled) {
    const uint32_t next=enabled?1u:0u;
    if (__atomic_exchange_n(&lowPowerState,next,__ATOMIC_ACQ_REL)!=next)
        wakeEpss();
}
extern "C" void gaokun_perf_notify_media_burst(unsigned durationMs) {
    if (!durationMs) return;
    const uint64_t start=nowMs();
    const uint64_t until=start+(durationMs>2000u?2000u:durationMs);
    uint64_t cur=load(mediaBoostUntilMs);
    while (until>cur && !__atomic_compare_exchange_n(&mediaBoostUntilMs,&cur,until,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE)) {}
    if (cur<=start && load(panelWindow)!=kPanelOff && load(workWakeMask)) wakeEpss();
}
extern "C" void gaokun_input_activity(void) {
    const uint64_t now=mach_absolute_time();
    // Keep the first unpresented input while successive reports stay
    // connected. Another producer may have installed a newer first
    // stamp without publishing lastInput yet. Recheck for a slot
    // retired by scanout while testing the gap.
    uint64_t pending=load(pendingInput);
    if (!pending || (!recent(now,load(lastInput),kInputFreshMs) &&
                     !recent(now,pending,kInputFreshMs)) ||
        !(pending=load(pendingInput))) {
        const uint64_t stamp=now?now:UINT64_MAX;
        // If scanout consumed the old slot, try the empty slot once.
        if (!__atomic_compare_exchange_n(&pendingInput,&pending,stamp,false,__ATOMIC_RELEASE,__ATOMIC_RELAXED) && !pending)
            __atomic_compare_exchange_n(&pendingInput,&pending,stamp,false,__ATOMIC_RELEASE,__ATOMIC_RELAXED);
    }
    // Replace a disconnected first stamp before publishing freshness.
    // Otherwise scanout could pair a new report with hours of idle.
    store(lastInput,now);
    __atomic_fetch_add(&inputSeq,1u,__ATOMIC_RELEASE);
    // Keep HID delivery and counters live. Only real work, not a
    // speculative input vote, should wake the GPU with the panel off.
    if (load(panelWindow)==kPanelOff) return;
    if (load(workWakeMask)&kWakeInput) wakeEpss();
#if GK3_MAIN
    gaokun_dcvs_notify_input();
#endif
}
extern "C" void gaokun_frame_timing(uint64_t start,uint64_t before,uint64_t done) {
    // A valid copy spans less than half a counter period, even across zero.
    if (done-start>UINT64_MAX/2 || before-start>done-start) return;
    const uint64_t n=load(frameCount);
    const Frame &prev=frames[n&1u];
    Frame &next=frames[(n+1u)&1u];
    const uint64_t prior=load(prev.done);
    const uint64_t priorWindow=load(prev.window);
    const uint32_t priorRun=load(prev.runLength);
    // A valid predecessor can have sequence zero after wrap.
    const uint64_t gap=(priorRun && done-prior<=UINT64_MAX/2)?done-prior:0u;
    store(next.done,done);
    store(next.gap,gap);
    store(next.flush,before-start);
    store(next.copy,done-before);
    store(next.flushSum,load(prev.flushSum)+(before-start));
    store(next.copySum,load(prev.copySum)+(done-before));
    // A subsequent present is an upper-level cadence measurement only.
    // Do not associate input with a frame that was already being copied.
    uint64_t pending=load(pendingInput);
    bool matched=false;
    if (pending && start-pending<=UINT64_MAX/2) {
        // Sample freshness before claiming this first stamp. A new
        // disconnected stream invalidates the CAS. A later report
        // in the same stream can belong to the next frame too.
        const auto afterStart=[start](uint64_t t) -> uint64_t {
            return t!=start && t-start<=UINT64_MAX/2 ? (t?t:UINT64_MAX) : 0;
        };
        const uint64_t last=load(lastInput);
        const uint64_t carry=afterStart(last);
        if (__atomic_compare_exchange_n(&pendingInput,&pending,carry,false,
                                        __ATOMIC_ACQ_REL,__ATOMIC_RELAXED)) {
            // An old producer can reclaim a slot emptied by the prior
            // frame. Its origin cannot use that frame's input to prove
            // continuity. Reports during the prior copy are eligible.
            matched=recent(start,pending,kInputFreshMs) ||
                    (recent(start,last,kInputFreshMs) &&
                     (!n || pending-(prior-load(prev.flush)-load(prev.copy))<=UINT64_MAX/2));
            // A connected input can update lastInput without changing
            // pendingInput between our snapshot and the successful CAS.
            const uint64_t late=carry?0:afterStart(load(lastInput));
            uint64_t empty=0;
            if (late)
                __atomic_compare_exchange_n(&pendingInput,&empty,late,false,__ATOMIC_RELEASE,__ATOMIC_RELAXED);
        }
    }
    store(next.inputGap,matched?done-pending:load(prev.inputGap));
    store(next.inputWindows,load(prev.inputWindows)+unsigned(matched));
    const uint64_t window=load(panelWindow);
    // A delayed report may finish publication after a blank and unblank.
    const bool visible=window!=kPanelOff &&
        (!window || start-(load(clockOrigin)+window-1u)<=UINT64_MAX/2);
    const bool continuous=visible && priorRun && priorWindow==window;
    const uint32_t run=continuous?priorRun:0u;
    store(next.window,visible?window:kPanelOff);
    store(next.runLength,run<UINT32_MAX?run+1u:run);
    const uint32_t costUs=visible?policyUs(done-start):0u;
    const uint32_t gapUs=continuous?policyUs(gap):0u;
    const bool heavy=gkepss::Governor::isHeavyFrame(costUs,gapUs);
    const bool fast=gapUs && gapUs<=gkepss::kFrame120GapMaxUs;
    const bool over=costUs>=(fast?gkepss::kFrame120OverUs:gkepss::kFrame60OverUs);
    const FrameDemand current{n+1u,done,costUs,gapUs};
    publishDemand(next.over,over?current:(continuous?readDemand(prev.over):FrameDemand{}));
    publishDemand(next.target,heavy && !over?current:(continuous?readDemand(prev.target):FrameDemand{}));
    store(frameCount,n+1u);
    if (heavy && load(panelWindow)==window && load(workWakeMask)) wakeEpss();
}
extern "C" void gaokun_perf_sample(char (*rows)[96]) {
    Frame f;
    const uint64_t n=readFrame(f,0,true);
    snprintf(rows[0],96,"EPSS mode=%u per=%x req=%u/%u state=%u/%u L3=%u temp_dC=%u",load(mode),load(perCpu),
        load(requested[0]),load(requested[1]),load(observed[0]),load(observed[1]),load(cacheKHz),load(temperature));
    const auto count64=[](uint64_t v) { return static_cast<unsigned long long>(v); };
    snprintf(rows[1],96,"FRAME n=%llu flushUs=%llu copyUs=%llu gapUs=%llu",count64(n),count64(toUs(f.flush)),
        count64(toUs(f.copy)),count64(toUs(f.gap)));
    snprintf(rows[2],96,"COST flushSumUs=%llu copySumUs=%llu inputN=%llu nextUs=%llu",count64(toUs(f.flushSum)),
        count64(toUs(f.copySum)),count64(f.inputWindows),count64(toUs(f.inputGap)));
    const auto get=GaokunTouchStats::get;
    snprintf(rows[3],96,"TP ready=%u match=%u irq=%u pkt=%u tip=%u hid=%u down=%u up=%u",get(gTouch.ready),get(gTouch.matched),
        get(gTouch.low),get(gTouch.packets),get(gTouch.contacts),get(gTouch.reports),get(gTouch.down),get(gTouch.up));
    snprintf(rows[5],96,"CONTACT press=%u tap=%u drag=%u cancel=%u two=%u lastMs=%u",get(gTouch.direct),
        get(gTouch.taps),get(gTouch.drags),get(gTouch.cancel),get(gTouch.two),get(gTouch.heldMs));
    snprintf(rows[4],96,"TPERR bus=%u len=%u id=%u hid=%u last=%x",get(gTouch.ioErrors),get(gTouch.badLength),
        get(gTouch.otherId),get(gTouch.hidErrors),get(gTouch.lastError));
}
