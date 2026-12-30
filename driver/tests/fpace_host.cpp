// SPDX-License-Identifier: BSD-2-Clause-Patent
// Compile the actual retake call, generated per-process yield, wait and gate
// notification. Only the XNU wait queue and try-lock are host fixtures.
#include <algorithm>
#include <cassert>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <thread>
#include "GaokunPresentProof.h"

using event_t=uint32_t *;
enum {THREAD_UNINT,THREAD_WAITING,THREAD_AWAKENED,THREAD_TIMED_OUT,THREAD_RESTART,NSEC_PER_USEC=1000};
#include "locks.inc"
bool preemption_enabled(){return true;}
bool ml_get_interrupts_enabled(){return true;}
bool ml_at_interrupt_context(){return false;}
int current_thread(){return 1;}
void thread_wakeup(event_t);
void clear_wait(int,int);
int assert_wait_timeout(event_t,int,unsigned,unsigned);
int thread_block(void *);
#include "GaokunWait.inc"
#include "driver.inc"
struct Connection {bool yieldHint_;};
void submit(bool foreign=true,int method=5) {
    constexpr int NativeAdrenoMethodWaitFence=9;
    Connection client{foreign};
    auto *connection=&client;
#include "yield.inc"
}
bool gaokun_live_take();
bool retake() {
    return
#include "retake.inc"
    ;
}

namespace {
enum Case {Immediate,UnlockFirst,DuringRegister,BeforeRegister,WakeReader,Timeout,Interrupt,Reject,WallClock};
Case mode;
std::mutex mutex;
std::condition_variable cv;
unsigned blocked,registered,clears,wakes,empty,tries;
uint64_t nowUs,notifiedUs,returnedUs[2];
bool resume;
using Clock=std::chrono::steady_clock;
thread_local Clock::time_point registeredAt;
thread_local unsigned id;
thread_local unsigned slice;
thread_local uint64_t startUs;
std::thread submitters[2];
unsigned spare;
void reset(Case c,uint64_t t) {
    assert(!gaokun_scan_waiter && !registered && t>=nowUs);
#if !BASELINE
    assert(!scanSleepers);
#endif
    mode=c;
    nowUs=t;
    notifiedUs=0;
    blocked=clears=wakes=empty=tries=0;
    resume=false;
    spare=1000;
}
}

int assert_wait_timeout(event_t e,int how,unsigned us,unsigned scale) {
    assert(e==&gaokun_scan_waiter && how==THREAD_UNINT && scale==1000 && us==1000);
    if(mode==Reject)return THREAD_RESTART;
    if(mode==BeforeRegister)gaokun_display_gate_released();
    {
        std::lock_guard<std::mutex> guard(mutex);
        ++registered;
        registeredAt=Clock::now();
        startUs=nowUs;
        slice=us;
    }
    if(mode==DuringRegister)gaokun_display_gate_released();
    return THREAD_WAITING;
}
void clear_wait(int thread,int status) {
    std::lock_guard<std::mutex> guard(mutex);
    assert(thread==1 && status==THREAD_AWAKENED && registered);
    --registered;
    ++clears;
}
void thread_wakeup(event_t e) {
    std::lock_guard<std::mutex> guard(mutex);
    assert(e==&gaokun_scan_waiter);
    ++wakes;
    if(!registered)++empty;
    else notifiedUs=nowUs;
    cv.notify_all();
}
int thread_block(void *) {
    if(mode==WakeReader)gaokun_display_gate_released();
    std::unique_lock<std::mutex> guard(mutex);
    assert(registered);
    ++blocked;
    cv.notify_all();
    if(mode==WallClock) {
        using namespace std::chrono;
        const bool signal=cv.wait_until(guard,registeredAt+microseconds(slice),[]{return notifiedUs!=0;});
        returnedUs[0]=duration_cast<microseconds>(Clock::now()-registeredAt).count();
        --registered;
        return signal?THREAD_AWAKENED:THREAD_TIMED_OUT;
    }
    if(mode==Immediate || mode==UnlockFirst)cv.wait(guard,[]{return resume;});
    --registered;
    if(mode==Interrupt)return THREAD_RESTART;
    returnedUs[id]=notifiedUs?notifiedUs:startUs+slice;
    return notifiedUs?THREAD_AWAKENED:THREAD_TIMED_OUT;
}
bool gaokun_live_take() {
    if(++tries>1)return mode==WakeReader;
    if(mode==WallClock) {
        submitters[0]=std::thread([] {submit();});
        std::unique_lock<std::mutex> guard(mutex);
        cv.wait(guard,[]{return blocked==1;});
        return true;
    }
    if(mode!=Immediate && mode!=UnlockFirst)return false;
    // Both generated yield sites can join the same XNU wait queue.
    submitters[0]=std::thread([] {id=0;submit();});
    submitters[1]=std::thread([] {
        id=1;
        assert(gaokun_wait_slice(&gaokun_scan_waiter,1u,1000u,&spare));
    });
    std::unique_lock<std::mutex> guard(mutex);
    cv.wait(guard,[]{return blocked==2;});
    nowUs+=100;
    guard.unlock();
    if(mode==UnlockFirst)gaokun_display_gate_released();
    return true;
}

#include "fpace_transition.inc"

int main() {

    unsigned timeouts=0,late=0,emptyCalls=0;
    // Place the yield 500 us before a 60 Hz boundary. The mock gate becomes
    // available 250 us after entry. This measures admission, never a flip.
    for(unsigned i=1;i<=60;++i) {
        const uint64_t boundary=uint64_t(i)*1000000/60;
        reset(Immediate,boundary-500);
        assert(retake() && tries==1 && !gaokun_scan_waiter);
        {
            std::lock_guard<std::mutex> guard(mutex);
            nowUs=boundary-250;
            resume=true;
        }
        cv.notify_all();
        for(auto &t:submitters)t.join();
        assert(wakes==(BASELINE?0u:1u) && !empty && spare==(BASELINE?0u:1000u));
        for(auto t:returnedUs) {
            assert(t==(BASELINE?boundary+500:boundary-400));
            timeouts+=t==boundary+500;
            late+=(t>nowUs?t:nowUs)>boundary;
        }
    }
    assert(timeouts==(BASELINE?120u:0u) && late==timeouts);
    reset(UnlockFirst,1100000);
    assert(retake() && wakes==1 && !empty);
    {std::lock_guard<std::mutex> guard(mutex);resume=true;}
    cv.notify_all();
    for(auto &t:submitters)t.join();
    assert(spare==1000 && returnedUs[0]==nowUs && returnedUs[1]==nowUs);
    for(Case c:{BeforeRegister,DuringRegister,WakeReader,Timeout,Interrupt,Reject}) {
        reset(c,nowUs+2000);
        assert(retake()==(c==WakeReader));
        assert(tries==((c==Interrupt || c==Reject)?1u:2u));
        assert(!gaokun_scan_waiter && !registered);
        if(c==BeforeRegister || c==DuringRegister)assert(clears==1 && !blocked);
        if(c==WakeReader)assert(wakes==1 && !empty && blocked==1);
        if(c==Timeout || c==Interrupt || c==Reject)assert(!wakes);
        emptyCalls+=empty;
    }
    assert(emptyCalls==(BASELINE?1u:0u));
    reset(Immediate,nowUs+2000);
    gaokun_scan_waiter=1;
    submit(false);submit(true,9);
    gaokun_display_gate_released();
    assert(!blocked && empty==(BASELINE?1u:0u));
    const auto prior=wakes;
    // No remaining scan hint, no pending panel watch and no flush waiters.
    for(unsigned tick=0;tick<600;++tick) {
        nowUs+=16667;
        submit();gaokun_display_gate_released();signalFlush();
    }
    assert(wakes==prior && !registered && !blocked && gaokun_flush_epoch()==600);
    std::printf("%s simulated 60Hz: trials=60 waits=120 timeout=%u late_admission=%u "
                "empty_wake_before_registration_or_no_waiter=%u idle_injections=600 "
                "idle_wakes=%u\n",BASELINE?"base":"patched",timeouts,late,emptyCalls+empty,wakes-prior);

    // A separate run gives the mock queue a real 1 ms steady-clock deadline.
    // The OS may deschedule either thread. Never assert a latency percentile.
    uint64_t times[60]{};
    unsigned signalled=0;
    const auto origin=Clock::now();
    for(unsigned i=0;i<60;++i) {
        std::this_thread::sleep_until(origin+std::chrono::microseconds(i*1000000/60));
        reset(WallClock,nowUs+16667);
        assert(retake());
        submitters[0].join();
        assert(!registered && !gaokun_scan_waiter);
        times[i]=returnedUs[0];
        signalled+=notifiedUs!=0;
    }
    std::sort(times,times+60);
    std::printf("%s host steady_clock: 60 trials, notified=%u timeouts=%u wait_us p50=%llu p95=%llu\n",
                BASELINE?"base":"patched",signalled,60-signalled,
                static_cast<unsigned long long>(times[29]),static_cast<unsigned long long>(times[56]));
    transition::check();
}
