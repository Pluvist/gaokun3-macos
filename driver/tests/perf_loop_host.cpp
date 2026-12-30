// SPDX-License-Identifier: BSD-2-Clause-Patent
// Keep the original integration scenario, substituting only the hooks needed
// to drive additional worker schedules. Each scenario runs in a new process.
#define main originalScenario
#define PE_parse_boot_argn originalBootArg
#define mock_host_statistics originalStats
#define assert_wait_timeout originalWait
#define thread_block originalBlock
#define IOSleep originalSleep
#include "perf_fixture.inc"
#undef IOSleep
#undef thread_block
#undef assert_wait_timeout
#undef mock_host_statistics
#undef PE_parse_boot_argn
#undef main

static const char *scenario;
static bool test(const char *name) { return !strcmp(scenario,name); }
static unsigned reads,waitMs;
static unsigned gear() { return gEpssRegs[(0x2000u+0x320u)/4u]; }
static void temperature(unsigned deciC) {
    for (unsigned i=1;i<=9;++i) gTsensRegs[(0xa0u+4*i)/4u]=deciC?((1u<<21)|deciC):0u;
}

extern "C" int gaokun_cpu8_online() { return !test("cpu-join") || gStep>=2; }
extern "C" void gaokun_dcvs_notify_input() {}
bool PE_parse_boot_argn(const char *key,void *value,int size) {
    if (test("existing")) return originalBootArg(key,value,size);
    if (!strcmp(key,"gk3") && size==4) {
        *static_cast<unsigned *>(value)=1u;
        return true;
    }
    if (test("profile")) return false; // Resolve gkfq via the real profile.
    return originalBootArg(key,value,size);
}

void mock_perf_published() {
    if (test("media") && gStep==5) {
        // After the worker's media snapshot but before it arms the quiet wait.
        gaokun_perf_notify_media_burst(12);
        assert(!gWakeupCount);
    }
}
extern "C" kern_return_t mock_host_statistics(host_t host,host_flavor_t flavor,host_info_t info,
                                                mach_msg_type_number_t *count) {
    ++reads;
    if (test("blank-failed") && gStep==2) return 1;
    if (test("failed") && gStep>=2) return 1;
    const auto result=originalStats(host,flavor,info,count);
    if (test("short") && gStep>=2) --*count;
    if (test("wake-short") && gStep==2) --*count;
    return result;
}

static void tick(unsigned ms,bool armed) {
    // Timed presents at 30 Hz interleaved with independent legacy swaps.
    if (test("mixed60") || test("mixed120")) {
        ++gStep;
        syncObservedFromVotes();
        static unsigned atBurst=0;
        if (gStep>=3 && gear()==5u) ++atBurst;
        if (gStep==502) {
            assert(atBurst<25 && gear()==1u);
            throw StopWorker{};
        }
        assert(ms==20);
        gCpuUser+=gStep==1?34:7;
        gCpuIdle+=gStep==1?66:93;
        const unsigned prev=(gStep-1)*20, now=prev+20;
        gNowNs+=20000000ULL;
        native_legacy_swap_accepted_count=now*(test("mixed60")?60u:120u)/1000;
        if (prev*30/1000!=now*30/1000) {
            const uint64_t end=1000000000ULL+(now*30/1000)*1000000000ULL/30;
            gaokun_frame_timing(end-1000000,end-875000,end);
        }
        if (gStep==2) assert(gear()==5u);
        return;
    }
    assert(++gStep<200);
    syncObservedFromVotes();
    if (test("cpu-join")) {
        // At 100 Hz seven CPUs supply 14 ticks per 20 ms, below the
        // 16-tick window. Do not fold these into the first eight-CPU read.
        const unsigned want=gStep==4?5u:4u;
        assert(ms==20 && gear()==want);
        for (unsigned i=0;i<4;++i) {
            const bool online=i!=1 || gStep>=3;
            assert(gEpssRegs[0x1320/4+i]==(online?want:0u));
            assert(gEpssRegs[0x2320/4+i]==want);
        }
        if (gStep==4) throw StopWorker{};
        if (gStep==1) gCpuUser+=14;
        if (gStep==2) gCpuIdle+=16;
        if (gStep==3) gCpuUser+=16;
        gNowNs+=ms*1000000ULL;
        return;
    }
    if (test("blank-load") || test("blank-failed") || test("wake-short")) {
        const bool wake=test("wake-short");
        if (gStep==1) {
            assert(gear()==(wake?0u:4u));
            gCpuUser+=wake?40:16;
        } else if (gStep==2) {
            assert(gear()==(wake?3u:5u));
            gaokun_perf_set_panel_off(!wake);
            // Unblank interrupts the wait. Blank is seen at the normal poll.
            if (wake) ms=1;
            else gCpuIdle+=16;
        } else if (gStep==3) {
            assert(gear()==(wake?4u:0u));
            // A short or failed edge read still needs a full baseline.
            if (!test("blank-load")) gCpuUser+=wake?16:40;
            else gCpuIdle+=40;
        } else if (gStep==4) {
            assert(gear()==(wake?4u:0u));
            gCpuUser+=wake?16:40;
        } else {
            assert(gear()==(wake?5u:3u));
            throw StopWorker{};
        }
        gNowNs+=ms*1000000ULL;
        return;
    }
    if (test("pin")) {
        assert(!armed && ms==100 && !gWakeupCount);
        if (gStep<=40) assert(gear()==4);
        if (gStep==1) gaokun_perf_set_panel_off(true);
        if (gStep==40) temperature(740);
        if (gStep==41) { assert(gear()==1); temperature(0); }
        if (gStep==42) { assert(gear()==0); throw StopWorker{}; }
        gNowNs+=ms*1000000ULL;
        return;
    }
    assert(ms==(gear()==0?50u:20u));
    if (test("burst-release")) {
        // One missed deadline then four mid-band frames with continuing
        // input and media hints must return from Burst to Foreground.
        if (gStep==6) { assert(gear()==4); throw StopWorker{}; }
        assert(gear()==(gStep==1?4u:5u));
        gaokun_input_activity();
        gaokun_perf_notify_media_burst(100);
        gNowNs+=ms*1000000ULL;
        const uint64_t cost=gStep==1?16000000:10000000;
        gaokun_frame_timing(gNowNs-cost,gNowNs-5000000,gNowNs);
        return;
    }
    if (test("yield-recovery")) {
        // A bad TSENS reading parks the worker. Recovery inside the GPU
        // hysteresis band must retain yield until the next cool reading.
        if (gStep==1) { gMockGpuLevel=5; gMockGpuTemp=580; }
        if (gStep==2) { assert(gear()==3); temperature(0); }
        if (gStep==3) {
            assert(gear()==0 && armed);
            gaokun_input_activity();
            assert(!gWakeupCount);
            temperature(400);
            gMockGpuTemp=565;
        }
        if (gStep==4) { assert(gear()==3); gMockGpuTemp=550; }
        if (gStep==5) { assert(gear()==4); throw StopWorker{}; }
        gNowNs+=ms*1000000ULL;
        return;
    }
    if (test("frozen") || test("failed") || test("short")) {
        if (gStep==1 || test("short")) gCpuUser+=100;
        if (gStep==2) assert(gear()==5);
        if (gStep==150) { assert(gear()==0); throw StopWorker{}; }
        gNowNs+=ms*1000000ULL;
        return;
    }
    if (gStep<=4) {
        assert(gear()==unsigned(5-gStep));
        gNowNs+=(gStep==1?5000ULL:100ULL)*1000000ULL;
        return;
    }
    if (test("media")) {
        if (gStep==5) assert(armed && gear()==0);
        if (gStep==6) assert(!armed && gear()==4 && reads==6);
        if (gStep<7) { gNowNs+=ms*1000000ULL; return; }
        assert(gear()==4 && reads==7); // resumed 20 ms cadence after quiet wake
        throw StopWorker{};
    }
    if (gStep==5) {
        assert(armed && gear()==0);
        const uint64_t end=gNowNs;
        if (test("fresh-input") || test("stale-input")) {
            gaokun_input_activity();
            assert(gWakeupCount==1);
            gNowNs+=150000000ULL-(test("fresh-input")?1u:0u);
            return;
        } else if (test("fresh-frame") || test("stale-frame")) {
            gaokun_frame_timing(end-15000000,end-10000000,end);
            assert(gWakeupCount==1);
            gNowNs+=100000000ULL-(test("fresh-frame")?1u:0u);
            return;
        } else if (test("round")) {
            // 1000.5 + 10499.5 us is exactly the 60 Hz target.
            gaokun_frame_timing(end-11500000,end-10499500,end);
        } else if (test("reset")) {
            native_legacy_swap_accepted_count=0;
            gaokun_frame_timing(end-15000000,end-14000000,end);
        } else if (test("gap")) {
            gaokun_frame_timing(end-9000000,end-8500000,end-8000000);
            gaokun_frame_timing(end-1000000,end-500000,end);
            gaokun_frame_timing(end-7500000,end-7000000,end); // no fresh gap
            assert(!gWakeupCount);
            gNowNs+=ms*1000000ULL;
            return;
        } else if (test("long-gap")) {
            gaokun_frame_timing(end-1000000,end-500000,end);
            gNowNs+=((1ULL<<32)+8333u)*1000ULL; // must not alias an 8.33 ms gap
            gaokun_frame_timing(gNowNs-7500000,gNowNs-7000000,gNowNs);
            assert(!gWakeupCount);
            gNowNs+=ms*1000000ULL;
            return;
        } else if (test("zero")) {
            gaokun_perf_notify_media_burst(0);
            assert(!gWakeupCount);
            throw StopWorker{};
        } else {
            if (test("cap")) temperature(650);
            if (test("rate")) { gMockGpuLevel=5; gMockGpuTemp=580; }
            gaokun_input_activity();
        }
        assert(gWakeupCount==1);
        gNowNs+=1000000ULL;
        return;
    }
    if (test("stale-input") || test("stale-frame")) {
        if (gStep==6) {
            assert(armed && gear()==0);
            gaokun_input_activity();
            assert(gWakeupCount==2);
            return;
        }
        assert(gear()==4);
    } else if (test("fresh-input") || test("fresh-frame")) {
        assert(gear()==4);
    } else if (test("cap")) {
        if (gStep==6) {
            assert(armed && gear()==3);
            gaokun_input_activity();
            gaokun_perf_notify_media_burst(10);
            gaokun_frame_timing(gNowNs-15000000,gNowNs-14000000,gNowNs);
            assert(gWakeupCount==1);
            gaokun_perf_set_panel_off(true);
            assert(gWakeupCount==2);
            return;
        }
        assert(armed && gear()==0);
    } else if (test("rate")) {
        assert(armed && gear()==3 && reads==5);
        if (gStep<15) {
            gaokun_input_activity();
            gNowNs+=1000000ULL;
            return;
        }
        // The early-wake path must still sample TSENS on every iteration.
        temperature(740);
        gaokun_input_activity();
        gNowNs+=1000000ULL;
        return;
    } else if (test("gap") || test("long-gap")) {
        assert(gear()==1);
    } else if (test("round")) {
        assert(gear()==3);
    } else {
        assert((test("profile") || test("reset")) && gear()==4);
    }
    throw StopWorker{};
}

void IOSleep(unsigned ms) {
    if (test("existing")) return originalSleep(ms);
    if (test("rate") && gStep==15) {
        assert(gear()==1 && reads==5);
        throw StopWorker{};
    }
    tick(ms,false);
}
wait_result_t assert_wait_timeout(event_t event,int interruptible,uint32_t ms,uint32_t scale) {
    waitMs=ms;
    return originalWait(event,interruptible,ms,scale);
}
wait_result_t thread_block(thread_continue_t next) {
    if (test("existing")) return originalBlock(next);
    tick(waitMs,true);
    gWaitArmed=false;
    return gWoken?THREAD_AWAKENED:THREAD_TIMED_OUT;
}
int main(int argc,char **argv) {
    assert(argc==2);
    scenario=argv[1];
    if (test("existing")) return originalScenario();
    initMockHardware();
    gEpssRegs[0x2000u/4u]=1u;
    if (test("wake-short")) gaokun_perf_set_panel_off(true);
    if (test("pin")) gBootGkfq=2;
    if (test("reset")) native_legacy_swap_accepted_count=42;
    gaokun_perf_start();
    assert(gWorkerFn);
    try { gWorkerFn(gWorkerArg,0); } catch (const StopWorker &) { return 0; }
    assert(false && "worker terminated before scenario completed");
}
