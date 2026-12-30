// SPDX-License-Identifier: BSD-2-Clause-Patent
// A690 single-writer GMU policy. Adapt the runtime HFI vote in
// UniXNU-sheng 969ce47b GpuPowerProbe.cpp, not its A740 levels or OOB.
#include "GaokunDcvs.h"
#include "GaokunGpuPerfStats.h"
#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/cpu_data.h>
#include <pexpert/pexpert.h>

extern "C" void gaokun_dcvs_retire(char *,size_t);
extern "C" void gaokun_dcvs_notify_input(void);
extern "C" void gaokun_dcvs_notify_submit(void);
extern "C" void gaokun_dcvs_observe_fence_complete(uint32_t us);
extern "C" void gaokun_dcvs_set_low_power(bool);
extern "C" void gaokun_dcvs_set_panel_off(bool);
extern "C" bool gaokun_ifpc_active(void);
extern "C" void gaokun_ifpc_idle_tick(bool panelOff);

extern "C" int gaokun_dcvs_read(char *,size_t);
extern "C" unsigned gaokun_dcvs_thermal_state(unsigned *,unsigned *);
extern "C" unsigned gaokun_dcvs_take_thermal_state(unsigned *,unsigned *);

namespace gaokun::dcvs {
enum Stage : unsigned { Sampling, Running, Retired, Failed };
struct State {
    unsigned enabled, stop, stage, current, reason, changes, high, bad, error, fwError;
    unsigned cooling, hottest, polls, busy, demand, recoveries, temperature, invalidReason;
    unsigned wakeArmed, wakePending, wakes, lowPower, lpmEnabled, panelOff;
    unsigned frameBudgetOn, frameBoosts, lastFrameUs, deafCount;
    uint64_t submitStamp, inputStamp, settledSinceUs;
};
static State st{};
static FenceCompleteCounter gFenceComplete{};
// Low half: latest TSENS sample, with a flag for an unpaired anchor.
// High half: largest valid reading since the EPSS worker last ran.
constexpr unsigned peakOnlyBit=1u<<15, sampleMask=0xffffu, tempMask=peakOnlyBit-1;
static unsigned get(const unsigned &n) {return __atomic_load_n(&n,__ATOMIC_ACQUIRE);}
static void put(unsigned &n,unsigned value) {__atomic_store_n(&n,value,__ATOMIC_RELEASE);}
static uint64_t get(const uint64_t &n) {return __atomic_load_n(&n,__ATOMIC_ACQUIRE);}
static void publishTemperature(unsigned sample) {
    const unsigned peak=sample&tempMask;
    unsigned old=get(st.temperature);
    // Only DCVS publishes. EPSS can clear the high half between the load
    // and CAS, in which case start a new interval with just this sample.
    for (;;) {
        const unsigned prior=old>>16;
        const unsigned next=sample|((peak>prior?peak:prior)<<16);
        if(__atomic_compare_exchange_n(&st.temperature,&old,next,false,
                                       __ATOMIC_RELEASE,__ATOMIC_RELAXED))return;
    }
}
static unsigned thermalState(unsigned *level,unsigned *tempDeciC,bool consume) {
    const bool running=get(st.stage)==Running;
    if(level)*level=running?get(st.current):0u;
    unsigned state=0;
    if(running)state=consume?__atomic_fetch_and(&st.temperature,sampleMask,__ATOMIC_ACQ_REL)
                            :get(st.temperature);
    const unsigned sample=state&sampleMask;
    const bool unpaired=(sample&peakOnlyBit)!=0;
    if(tempDeciC)*tempDeciC=unpaired?0u:sample;
    const unsigned bound=unpaired?(sample&tempMask):0u;
    const unsigned pending=consume?state>>16:0u;
    return pending>bound?pending:bound;
}
static uint64_t stampUs(uint64_t stamp) {
    uint64_t ns=0;
    absolutetime_to_nanoseconds(stamp,&ns);
    return ns/1000;
}
static uint64_t nowUs() {return stampUs(mach_absolute_time());}
enum WakeBit : unsigned { WakeInput = 1u, WakeSubmit = 2u, WakeLpm = 4u, WakePanel = 8u };
// Arming the wait that straddles the idle deadline must not wake the
// worker for a continuing light stream just before that deadline.
static bool submitCanWake(uint64_t stamp, uint64_t settledSinceUs) {
    return !settledSinceUs || Activity::afterIdle(stampUs(stamp),settledSinceUs);
}
static void wakeWorker(unsigned bit, uint64_t *stamp=nullptr) {
    uint64_t now=0, prior=0;
    if(stamp) {
        // The timestamp is also the wake sequence. Input sources can race,
        // so a preempted notifier must not overwrite a newer event.
        now=mach_absolute_time();
        prior=get(*stamp);
        while(prior<now && !__atomic_compare_exchange_n(stamp,&prior,now,false,
                                                         __ATOMIC_RELEASE,__ATOMIC_RELAXED)) {}
    }
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    if (__atomic_load_n(&st.wakeArmed, __ATOMIC_ACQUIRE) & bit) {
        // A delayed producer can help a preempted publisher signal.
        // Skip a duplicate only once even the published event has expired.
        if(stamp && prior>=now && Activity::afterIdle(nowUs(),stampUs(prior)))return;
        if(bit==WakeSubmit && !submitCanWake(prior>now ? prior : now,get(st.settledSinceUs)))return;
        if (!__atomic_exchange_n(&st.wakePending, 1u, __ATOMIC_ACQ_REL))
            thread_wakeup(event_t(&st.wakePending));
    }
}
static void sleepOrWake(unsigned ms, unsigned wakeMask, uint64_t expectedSubmit,
                        uint64_t expectedInput, unsigned expectedLpm, unsigned expectedPanelOff,
                        uint64_t settledSinceUs=0) {
    if (!wakeMask) {
        if (get(st.stop)) return;
        if (assert_wait_timeout(event_t(&st.wakePending), THREAD_UNINT, ms, kMillisecondScale) != THREAD_WAITING)
            return;
        if (get(st.stop)) {
            clear_wait(current_thread(), THREAD_AWAKENED);
            return;
        }
        thread_block(THREAD_CONTINUE_NULL);
        return;
    }
    auto changed = [&]() {
        const auto submit=get(st.submitStamp);
        return ((wakeMask & WakeSubmit) && submit != expectedSubmit && submitCanWake(submit,settledSinceUs)) ||
               ((wakeMask & WakeInput) && get(st.inputStamp) != expectedInput) ||
               ((wakeMask & WakeLpm) && get(st.lowPower) != expectedLpm) ||
               ((wakeMask & WakePanel) && get(st.panelOff) != expectedPanelOff);
    };
    __atomic_store_n(&st.wakePending, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&st.settledSinceUs, settledSinceUs, __ATOMIC_RELEASE);
    __atomic_store_n(&st.wakeArmed, wakeMask, __ATOMIC_SEQ_CST);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    if (get(st.stop) || changed()) {
        put(st.wakeArmed, 0u);
        if (!get(st.stop)) put(st.wakes, get(st.wakes) + 1);
        return;
    }
    if (assert_wait_timeout(event_t(&st.wakePending), THREAD_UNINT, ms, kMillisecondScale) != THREAD_WAITING) {
        put(st.wakeArmed, 0u);
        return;
    }
    if (get(st.stop) || __atomic_exchange_n(&st.wakePending, 0u, __ATOMIC_ACQ_REL) || changed()) {
        clear_wait(current_thread(), THREAD_AWAKENED);
        put(st.wakeArmed, 0u);
        if (!get(st.stop)) put(st.wakes, get(st.wakes) + 1);
        return;
    }
    const auto rc = thread_block(THREAD_CONTINUE_NULL);
    put(st.wakeArmed, 0u);
    // A quiet timeout has no notification to consume. A late publisher
    // can still race disarming, so the next arm always resets the latch.
    if (rc == THREAD_AWAKENED || get(st.wakePending))
        (void)__atomic_exchange_n(&st.wakePending, 0u, __ATOMIC_ACQ_REL);
    if (rc == THREAD_AWAKENED && !get(st.stop))
        put(st.wakes, get(st.wakes) + 1);
}

// Only the worker owns the live HFI queue, including the last floor vote.
// A timeout/uncertain notify poisons it. Never recreate or resend a command.
static uint64_t deadline;
static int waitAck(void *cookie) {
    auto *gmu=static_cast<A690GmuDevice *>(cookie);
    if(!gmu || gmu->poisoned || nowUs()>=deadline)return -1;
    IOSleep(1);
    return nowUs()>=deadline ? -1 : 0;
}
static bool send(Platform &p,unsigned level) {
    auto &d=*p.device;
    auto &gmu=d.gmu;
    auto &h=gmu.hfi;
    uint32_t rpmh=0,ready=0,reset=0,fault=0;
    if(gmu.poisoned || h.poisoned || h.pending_header || h.cookie!=&gmu ||
       !gmu.startup.completed || !d.gx.gx_on || d.gx.vote_status || d.gx.vote_error ||
       !telemetry::accessible(p, !gaokun_ifpc_active()) || !telemetry::word(p.io[2],0x5000,reset) || reset ||
       !telemetry::word(p.io[2],0x5180,ready) || !(ready&1) ||
       !telemetry::word(p.io[2],0x5192,fault) || (fault&0x800000) ||
       !telemetry::word(p.io[2],0x50e8,rpmh) || (rpmh&0xf11)!=0xf11 ||
       d.hfi.gpu_count!=9 || d.hfi.gpu[1].hz!=270000000) {
        put(st.error,101);
        return false;
    }
    if(level!=floorLevel && !dcvsBudget(p.rsc,d,level)) {
        put(st.error,102);
        return false;
    }
    if(level!=floorLevel && get(st.stop))return true;
    // Linux a6xx_hfi_set_freq: blocking command 30. The A690 HFI table
    // contains only DDR index 0. The HLOS interconnect votes stay intact.
    const uint32_t request[3]={1,level,0};
    uint32_t reply[16]{},error=0;
    size_t count=0;
    deadline=nowUs()+100000;
    const auto rc=AdrenoHfiExchange(&h,30,request,3,100,waitAck,reply,16,&count,&error);
    if(rc!=AdrenoHfiSuccess || error || h.poisoned || h.pending_header) {
        put(st.fwError,error);
        put(st.error,rc ? unsigned(rc) : 103);
        return false;
    }
    put(st.current,level);
    if(level>get(st.high))put(st.high,level);
    put(st.changes,get(st.changes)+1);
    return true;
}

static void run(void *cookie,wait_result_t) {
    auto &p=*static_cast<Platform *>(cookie);
    thread_set_thread_name(current_thread(),"gaokun-gpu-dcvs");
    Policy policy{};
    ReadingWindow window{};
    StreamLoad stream{};
    auto submitted=get(st.submitStamp);
    auto inputSeen=get(st.inputStamp);
    unsigned fbArg=1u;
    PE_parse_boot_argn("gk-dcvs-frame",&fbArg,sizeof(fbArg));
    const bool frameBudgetOn=(fbArg!=0u);
    put(st.frameBudgetOn,unsigned(frameBudgetOn));
    FenceTracker fenceTracker{};
    fenceTracker.seed(gFenceComplete);
    unsigned lpmArg=1u;
    PE_parse_boot_argn("gk-lpm-gpu",&lpmArg,sizeof(lpmArg));
    const bool lpmEnabled=(lpmArg!=0u);
    put(st.lpmEnabled,lpmEnabled?1u:0u);
    unsigned misses=0, faults=0;
    Qualification recovery{};
    bool recheck=false;
    // Keep the qualified GMU-only cadence on the SYSMEM profile.
    // CP table-switch validation applies to the ordered M9 path when IFPC is off.
    const bool ifpcOn=gaokun_ifpc_active();
    const bool checkCp=livePanel && livePanel->orderedScan && !ifpcOn;
    const bool rotationGuard=livePanel && livePanel->timed;
    while(!get(st.stop)) {
        if(rotationGuard && !gaokun_rotation_active()) {
            put(st.reason,Shutdown);
            break; // normal floor request below, never replay a failed vote
        }
        const unsigned curPanelOff=get(st.panelOff);
        if(ifpcOn && !get(st.stop))
            gaokun_ifpc_idle_tick(curPanelOff!=0u);
        Reading sample{};
        int peak=0;
        const unsigned mask=gaokun_gpuss_temperature(&peak);
        const auto start=nowUs();
        const unsigned rc=telemetry::readCounters(p,sample.c,checkCp);
        const auto end=nowUs();
        sample.us=start+(end-start)/2;
        const unsigned curLowPower=get(st.lowPower);
        unsigned busy=0;
        const bool ok=!rc && end>=start && end-start<=1000;
        const bool sensors=mask==255 && peak>0 && peak<=1250;
        if(!window.cur.us && ok) {
            policy.observeAnchor(sensors,peak);
            put(st.cooling,policy.cooling);
            // A new counter anchor supplies no load delta, but a valid
            // rising TSENS peak can already tighten the joint EPSS cap.
            // After a missing sensor EPSS may still hold a hotter peak.
            if(sensors) {
                const auto prior=get(st.temperature)&tempMask;
                if(unsigned(peak)>prior)
                    publishTemperature(unsigned(peak) | (!prior && misses ? peakOnlyBit : 0u));
                if(unsigned(peak)>get(st.hottest))put(st.hottest,unsigned(peak));
            }
            window.record(sample,checkCp);
            sleepOrWake(checkCp?50:20,0u,submitted,inputSeen,curLowPower,curPanelOff);
            continue;
        }
        const auto seq=get(st.submitStamp);
        const auto inSeq=get(st.inputStamp);
        const Activity activity{seq!=submitted ? stampUs(seq) : 0,
                                inSeq!=inputSeen ? stampUs(inSeq) : 0};
        submitted=seq;
        inputSeen=inSeq;
        const Reading *ref=ok ? window.reference(sample.us,checkCp) : nullptr;
        const bool valid=ok && ref!=nullptr && loadPct(*ref,sample,busy,checkCp);
        const auto utilization=perfstats::Utilization::interval(window.cur,sample,valid);
        // A run of unreliable deltas during heavy context switching must
        // return to the floor. Requalify here, with the same owner and HFI
        // queue, before allowing another demand vote. Never retry an HFI
        // error or keep polling a device that has become inaccessible.
        const bool fault=rc>=1 && rc<=3;
        faults=fault ? faults+1 : 0;
        if(recheck && recovery.observe(valid && sensors && peak<=cool,
                                        ref!=nullptr && sample.c.busy>ref->c.busy)) {
            recheck=false;
            recovery={};
            put(st.recoveries,get(st.recoveries)+1);
        }
        const unsigned cur=get(st.current);
        // Only consecutive, same-level intervals count. An early wake
        // using the older anchor would count part of the last poll twice.
        Trend trend=Trend::Normal;
        if(valid && ref==&window.cur && !activity.inputUs && (cur==2 || policy.settledLow))
            trend=stream.observe(*ref,sample,cur,busy);
        else stream={};
        if(ok)window.record(sample,checkCp);
        else window.reset();
        const FrameSample frame=fenceTracker.sample(
            gFenceComplete,gaokun::gaokun_runtime_hz(),frameBudgetOn && !recheck);
        const auto now=nowUs();
        const bool prevDeaf=(policy.deafUntilUs!=0ULL && now<policy.deafUntilUs);
        const bool lpmActive=lpmEnabled && (curLowPower!=0u);
        auto decision=policy.step(cur,now,recheck ? Activity{} : activity,busy,mask,peak,valid,
                                  trend,frame,lpmActive ? kLowPowerMaxLevel : kMaxLevel);
        decision=clampDecisionForLowPower(decision,lpmActive);
        if(decision.level!=cur || decision.reason==Demand || decision.reason==Quiet || policy.cooling)
            stream={};
        if(get(st.stop))break;
        const bool nowDeaf=(policy.deafUntilUs!=0ULL && now<policy.deafUntilUs);
        if(policy.frameBoosted)put(st.frameBoosts,get(st.frameBoosts)+1u);
        put(st.lastFrameUs,policy.lastFrameUs);
        if(!prevDeaf && nowDeaf)put(st.deafCount,get(st.deafCount)+1u);
        put(st.reason,decision.reason);
        put(st.polls,get(st.polls)+1);
        put(st.demand,get(st.demand)+unsigned(activity.submitUs || activity.inputUs));
        put(st.busy,valid ? busy : 101);
        gaokun::publishPerfStats(utilization,get(st.recoveries),sample.us,false);
        put(st.cooling,policy.cooling);
        publishTemperature(sensors ? unsigned(peak) : 0);
        if(mask==255 && peak>0 && unsigned(peak)>get(st.hottest))put(st.hottest,unsigned(peak));
        if(decision.reason==Invalid) {
            put(st.bad,get(st.bad)+1);
            put(st.invalidReason,rc ? rc : !ok ? 5u : !valid ? 6u : 7u);
            if(++misses>=3)recheck=true;
        } else misses=0;
        if(decision.level!=cur && !send(p,decision.level))break;
        if(faults>=3) {put(st.error,104);break;}
        if(get(st.stop))break;
        const unsigned sleepMs=pollIntervalMs(checkCp,decision.level,misses);
        const bool canEarlyWindow=misses==0 && !recheck && !policy.cooling &&
                                  window.canEarlyWake(uint64_t(sleepMs)*1000u,checkCp);
        unsigned wakeMask=0u;
        if(canEarlyWindow) {
            if(decision.level==floorLevel) {
                wakeMask=WakeInput;
                if(policy.wakeOnSubmit(nowUs(),uint64_t(sleepMs)*1000u))wakeMask|=WakeSubmit;
            }
            if(lpmEnabled) wakeMask|=WakeLpm;
            if(ifpcOn) wakeMask|=WakePanel;
        }
        sleepOrWake(sleepMs,wakeMask,submitted,inputSeen,curLowPower,curPanelOff,
                    policy.settledLow ? policy.lastDemand : 0);
    }
    // No new request after a failed HFI transaction. Report the last ACK
    // and uncertainty explicitly. A failed budget check sent no command.
    if(get(st.stop))put(st.reason,Shutdown);
    if(get(st.current)!=floorLevel && (!get(st.error) || get(st.error)==102))
        (void)send(p,floorLevel);
    put(st.stage,get(st.error)?Failed:Retired);
    thread_terminate(current_thread());
}

// Journal thread only: require three consecutive usable pairs, including
// actual CP progress at least once, before publishing the runtime worker.
static unsigned sample(Platform &p,char (*rows)[96],unsigned rc,unsigned mask,
                       int peak,const telemetry::Counters &v,uint64_t us) {
    static Reading last{};
    static Qualification start;
    put(st.enabled,1);
    if(get(st.stage)==Sampling && !get(st.stop)) {
        unsigned busy=0;
        const Reading cur{v,us};
        const bool usable=!rc && mask==255 && peak>0 && peak<=cool;
        const bool checkCp=livePanel && livePanel->orderedScan && !gaokun_ifpc_active();
        const bool ready=start.observe(usable && loadPct(last,cur,busy,checkCp),cur.c.busy>last.c.busy);
        last=usable?cur:Reading{};
        if(ready && !get(st.stop)) {
            bool budgetOk=true;
            for(unsigned lv=floorLevel;lv<=6u;++lv) {
                if(!dcvsBudget(p.rsc,*p.device,lv)) {budgetOk=false;break;}
            }
            if(!budgetOk) {
                put(st.error,102);put(st.stage,Failed);
            } else {
                put(st.current,floorLevel);put(st.high,floorLevel);
                put(st.stage,Running);
                thread_t thread=nullptr;
                if(kernel_thread_start(run,&p,&thread)==KERN_SUCCESS)thread_deallocate(thread);
                else {put(st.error,105);put(st.stage,Failed);}
            }
        }
    }
    snprintf(rows[0],96,"DCVS state=%u good=%u ack=%u high=%u votes=%u reason=%u err=%u fw=%u",
        get(st.stage),start.good,get(st.current),get(st.high),get(st.changes),get(st.reason),
        get(st.error),get(st.fwError));
    snprintf(rows[1],96,"DCVS polls=%u active=%u busy=%u bad=%u cooling=%u max_dC=%u rec=%u",
        get(st.polls),get(st.demand),get(st.busy),get(st.bad),get(st.cooling),get(st.hottest),
        get(st.recoveries));
    return 2;
}
} // namespace gaokun::dcvs

extern "C" void gaokun_dcvs_notify_input(void) {
    using namespace gaokun::dcvs;
    wakeWorker(WakeInput,&st.inputStamp);
}

extern "C" void gaokun_dcvs_notify_submit(void) {
    using namespace gaokun::dcvs;
    wakeWorker(WakeSubmit,&st.submitStamp);
}

extern "C" void gaokun_dcvs_observe_fence_complete(uint32_t us) {
    gaokun::dcvs::gFenceComplete.record(us);
}

extern "C" void gaokun_dcvs_set_low_power(bool enabled) {
    using namespace gaokun::dcvs;
    const unsigned next=enabled?1u:0u;
    if(__atomic_exchange_n(&st.lowPower,next,__ATOMIC_SEQ_CST)!=next)
        wakeWorker(WakeLpm);
}

extern "C" void gaokun_dcvs_set_panel_off(bool off) {
    using namespace gaokun::dcvs;
    const unsigned next=off?1u:0u;
    if(__atomic_exchange_n(&st.panelOff,next,__ATOMIC_SEQ_CST)!=next)
        wakeWorker(WakePanel);
}

extern "C" unsigned gaokun_dcvs_thermal_state(unsigned *level,unsigned *tempDeciC) {
    return gaokun::dcvs::thermalState(level,tempDeciC,false);
}

extern "C" unsigned gaokun_dcvs_take_thermal_state(unsigned *level,unsigned *tempDeciC) {
    return gaokun::dcvs::thermalState(level,tempDeciC,true);
}

extern "C" int gaokun_dcvs_read(char *text,size_t bytes) {
    using namespace gaokun::dcvs;
    if(!text || !bytes)return 0;
    const unsigned lpmActive=(get(st.lpmEnabled) && get(st.lowPower))?1u:0u;
    const int n=snprintf(text,bytes,
        "state=%u ack=%u high=%u votes=%u reason=%u err=%u fw=%u polls=%u active=%u "
        "busy=%u bad=%u lastBad=%u cooling=%u max_dC=%u wakes=%u fb=%u fhit=%u fus=%u deaf=%u lpm=%u",
        get(st.stage),get(st.current),get(st.high),get(st.changes),get(st.reason),
        get(st.error),get(st.fwError),get(st.polls),get(st.demand),get(st.busy),
        get(st.bad),get(st.invalidReason),get(st.cooling),get(st.hottest),get(st.wakes),
        get(st.frameBudgetOn),get(st.frameBoosts),get(st.lastFrameUs),get(st.deafCount),lpmActive);
    return n>0 && size_t(n)<bytes?n+1:0;
}

extern "C" void gaokun_dcvs_retire(char *text,size_t bytes) {
    using namespace gaokun::dcvs;
    // Called before the normal IOPM shutdown notification, before the
    // journal lock. Never run GMU commands in the shutdown or panic path.
    put(st.stop,1);
    if(!get(st.enabled))return;
    if(preemption_enabled() && ml_get_interrupts_enabled()) {
        // A notification before assert_wait can leave the latch set
        // across a later unarmed sleep. Stop must wake that waiter too.
        put(st.wakePending,1u);
        thread_wakeup(event_t(&st.wakePending));
        const auto limit=nowUs()+350000;
        while(get(st.stage)==Running && nowUs()<limit)IOSleep(1);
    }
    snprintf(text,bytes,"DCVS retire=%u ack=%u err=%u votes=%u\n",
        get(st.stage),get(st.current),get(st.error),get(st.changes));
}
