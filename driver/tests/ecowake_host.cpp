// SPDX-License-Identifier: BSD-2-Clause-Patent
// Deliver events on a simulated clock independent of the poll schedule.
// A blocked worker can only run again on an actual wake or its timeout.
#include <atomic>
#include <thread>
#define main originalScenario
#define mock_host_statistics originalStats
#define thread_wakeup originalWake
#define assert_wait_timeout originalWait
#define thread_block originalBlock
#define IOSleep originalSleep
#include "perf_fixture.inc"
#undef IOSleep
#undef thread_block
#undef assert_wait_timeout
#undef thread_wakeup
#undef mock_host_statistics
#undef main

static const char *label,*scenario;
static bool baseline,armInjected,propInjected,completeAtWake;
static unsigned reads,inputs,waitMs,elapsed,lastPoll;
static bool test(const char *name) { return !strcmp(scenario,name); }
static unsigned gear() { return gEpssRegs[(0x2000u+0x320u)/4u]; }
static bool replay() { return test("interactive") || test("middle") || test("wrap32") || test("wrap64"); }

extern "C" int gaokun_cpu8_online() { return 1; }
extern "C" void gaokun_dcvs_notify_input() { ++inputs; }
extern "C" kern_return_t mock_host_statistics(host_t host,host_flavor_t flavor,host_info_t info,
                                                mach_msg_type_number_t *count) {
    ++reads;
    return originalStats(host,flavor,info,count);
}
void thread_wakeup(event_t event) {
    if (test("release") && elapsed==17) {
        char rows[6][96]{};
        gaokun_perf_sample(rows);
        assert(!strcmp(rows[1],"FRAME n=1 flushUs=4000 copyUs=11000 gapUs=0"));
        completeAtWake=!strcmp(rows[2],"COST flushSumUs=4000 copySumUs=11000 inputN=1 nextUs=16000");
    }
    originalWake(event);
}
void mock_perf_published() {
    if (test("arming") && elapsed==1 && !propInjected) {
        propInjected=true;
        gaokun_input_activity(); // between decision and wait
    }
}
wait_result_t assert_wait_timeout(event_t event,int interruptible,uint32_t ms,uint32_t scale) {
    waitMs=ms;
    auto result=originalWait(event,interruptible,ms,scale);
    if (test("arming") && elapsed==1 && !armInjected) {
        armInjected=true;
        gaokun_input_activity(); // between assert_wait_timeout and thread_block
    }
    return result;
}

// A fresh input arrives seven ms into a quiet wait. Follow with an overrun,
// four mid-band frames, a joint cap staircase, and a long idle recovery.
static void interactive(unsigned ms,bool armed) {
    constexpr unsigned first=3207;
    if (elapsed>=3000 && elapsed<first) assert(gear()==0 && armed && ms==50);
    if (elapsed>=first) {
        const unsigned age=elapsed-first;
        if (age==0) assert(!armed && gear()==4 && gWakeupCount==1);
        if (age>=20 && age<100) assert(gear()==5);
        if (age==100) assert(gear()==4);
        if (age==120) assert(gear()==3);
        if (age==140) assert(gear()==2);
        if (age==160) assert(gear()==1);
        if (age==180) assert(gear()==4);
        if (age>=3000) {
            assert((baseline && test("wrap64")) || (armed && gear()==0));
            throw StopWorker{};
        }
        if (age<=180) assert(ms==20);
        if (age==100) gMockGpuTemp=650;
        if (age==120) gMockGpuTemp=690;
        if (age==140) gMockGpuTemp=740;
        if (age==160) gMockGpuTemp=420;
    }
    const bool trigger=elapsed<first && elapsed+ms>=first;
    const unsigned delta=trigger?first-elapsed:ms;
    elapsed+=delta;
    gNowNs+=uint64_t(delta)*1000000;
    gCpuIdle+=100;
    if (trigger) {
        for (unsigned i=0;i<8;++i) gaokun_input_activity();
        assert(gWoken && gWakeupCount==1);
        gaokun_perf_notify_media_burst(200);
    } else if (elapsed>first && elapsed<=first+100) {
        gaokun_frame_timing(gNowNs-(elapsed==first+20?15000000:10000000),gNowNs-5000000,gNowNs);
    }
}

static void middleLoad(unsigned ms) {
    if (elapsed>=3000 && elapsed<=24000) assert(gear()==3);
    if (elapsed>=27000) {
        assert(gear()==0 && !gWakeupCount);
        throw StopWorker{};
    }
    elapsed+=ms;
    gNowNs+=uint64_t(ms)*1000000;
    const unsigned busy=elapsed>24000?0:(elapsed%400<200?14:17);
    gCpuUser+=busy;
    gCpuIdle+=100-busy;
    if (busy) {
        // Four calm frames per second let the governor leave the boot tier.
        const unsigned cost=elapsed%1000<80?3000000:10000000;
        gaokun_frame_timing(gNowNs-cost,gNowNs-cost/2,gNowNs);
    }
}

static void advance(unsigned ms,bool armed) {
    syncObservedFromVotes();
    assert(++gStep<2000);
    if (test("middle")) return middleLoad(ms);
    if (replay()) return interactive(ms,armed);
    if (test("blank")) {
        if (elapsed==997) { // unblank before the 50 ms timeout
            // The CPU sees the recent activity on unblank. No speculative
            // GPU input notification should escape while the display is off.
            assert(!armed && gear()==4 && inputs==(baseline?997u:0u) && gWakeupCount==1 && reads==21);
            throw StopWorker{};
        }
        assert(armed && gear()==0 && ms==50 && !gWakeupCount);
    } else if (test("release") && elapsed==17) {
        assert(!armed && gear()==5 && (baseline || completeAtWake));
        throw StopWorker{};
    } else if (test("hot") && elapsed>=2) {
        assert(!armed && gear()==1 && elapsed<=21 && reads<=2);
        throw StopWorker{};
    } else if (test("arming") && elapsed>=21) {
        assert(propInjected && armInjected && inputs==3);
        assert(baseline || (gWakeupCount==1 && gWaitArmCount==3));
        throw StopWorker{};
    } else {
        assert(armed && gear()==3 && ms==20 && elapsed-lastPoll<=20);
    }
    lastPoll=elapsed;
    for (unsigned i=0;i<ms;++i) {
        ++elapsed;
        gNowNs+=1000000;
        if (test("blank")) {
            gaokun_input_activity();
            if (!(elapsed%20)) {
                gaokun_perf_notify_media_burst(40);
                gaokun_frame_timing(gNowNs-15000000,gNowNs-11000000,gNowNs);
            }
            assert(!gWoken);
            if (elapsed==997) gaokun_perf_set_panel_off(false);
        } else if (test("touch240") || test("touch1000")) {
            const unsigned hz=test("touch240")?240u:1000u;
            if (elapsed==1+inputs*1000/hz) gaokun_input_activity();
            if (elapsed==1000) {
                assert(inputs==hz && reads>=48 && reads<=50);
                assert(baseline || (gWakeupCount==1 && gStep==51));
                throw StopWorker{};
            }
        } else if (elapsed==1) {
            gaokun_input_activity();
        } else if (test("release") && elapsed==17) {
            gaokun_frame_timing(gNowNs-15000000,gNowNs-11000000,gNowNs);
            assert(gWoken);
        } else if (test("hot") && elapsed==2) {
            gTsensRegs[0xa4/4]=(1u<<21)|740u;
            gaokun_input_activity();
        }
        if (elapsed==1 && !test("blank")) assert(gWoken);
        if (gWoken) return;
    }
}
void IOSleep(unsigned ms) { advance(ms,false); }
wait_result_t thread_block(thread_continue_t) {
    advance(waitMs,true);
    gWaitArmed=false;
    return gWoken?THREAD_AWAKENED:THREAD_TIMED_OUT;
}

// The display producer changes each field every frame. Both rows must
// describe the same completed frame even when sampled during publication.
static void snapshot() {
    std::atomic<bool> stop{false};
    std::atomic<bool> ready{false};
    std::thread display([&] {
        for (uint64_t n=1;!stop.load();++n) {
            const uint64_t end=n*10000000;
            gaokun_frame_timing(end-3000,end-(1+n%2)*1000,end);
            if (n==1) ready=true;
        }
    });
    while (!ready.load()) std::this_thread::yield();
    unsigned mismatches=0;
    for (unsigned i=0;i<20000;++i) {
        char rows[6][96]{};
        gaokun_perf_sample(rows);
        unsigned long long n,f,c,g,fSum,cSum;
        assert(sscanf(rows[1],"FRAME n=%llu flushUs=%llu copyUs=%llu gapUs=%llu",&n,&f,&c,&g)==4);
        assert(sscanf(rows[2],"COST flushSumUs=%llu copySumUs=%llu",&fSum,&cSum)==2);
        if (!n || fSum!=n+n/2 || cSum!=n+(n+1)/2 || f!=2-n%2 || c!=1+n%2
            || g!=(n>1?10000u:0u)) ++mismatches;
    }
    stop=true;
    display.join();
    printf("%s snapshot inconsistent=%u/20000\n",label,mismatches);
    assert(baseline || !mismatches);
}

static void frameWrap() {
    constexpr uint64_t ms=1000000;
    gaokun_frame_timing(0-22*ms,0-21*ms,0-20*ms);
    gNowNs=0-12*ms;
    gaokun_input_activity();
    gaokun_frame_timing(0-10*ms,0-6*ms,0);
    gNowNs=0;
    gaokun_input_activity();
    gaokun_frame_timing(0-ms,0,2*ms); // began before the input
    gaokun_frame_timing(2*ms,3*ms,8*ms);
    gaokun_frame_timing(10*ms,9*ms,11*ms); // invalid order, ignored
    gaokun_frame_timing(10*ms,12*ms,11*ms);
    char rows[6][96]{};
    gaokun_perf_sample(rows);
    printf("%s frame-wrap %s %s\n",label,rows[1],rows[2]);
    if (!baseline) {
        assert(!strcmp(rows[1],"FRAME n=4 flushUs=1000 copyUs=5000 gapUs=6000"));
        assert(!strcmp(rows[2],"COST flushSumUs=7000 copySumUs=14000 inputN=2 nextUs=8000"));
    }
}

int main(int argc,char **argv) {
    assert(argc==3);
    label=argv[1];
    baseline=!strcmp(label,"bb4eecf");
    scenario=argv[2];
    if (test("snapshot")) { snapshot(); return 0; }
    if (test("frame-wrap")) { frameWrap(); return 0; }
    initMockHardware();
    gEpssRegs[0x2000u/4u]=1;
    if (replay()) {
        gCpuUser=gCpuIdle=UINT32_MAX-3000;
        if (test("wrap32")) gNowNs=((1ULL<<32)-3320)*1000000;
        if (test("wrap64")) gNowNs=0ULL-3320000000ULL;
    } else if (test("blank")) gaokun_perf_set_panel_off(true);
    else { gMockGpuLevel=5; gMockGpuTemp=580; }
    gaokun_perf_start();
    assert(gWorkerFn);
    try { gWorkerFn(gWorkerArg,0); } catch (const StopWorker &) {
        printf("%s %s ms=%u inputs=%u wakes=%u waits=%u cpuReads=%u",
               label,scenario,elapsed,inputs,gWakeupCount,gWaitArmCount,reads);
        if (test("release")) printf(" completeAtWake=%u",unsigned(completeAtWake));
        if (replay()) printf(" finalGear=%u",gear());
        puts("");
        return 0;
    }
    assert(false && "unexpected worker exit");
}
