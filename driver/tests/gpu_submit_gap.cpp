// SPDX-License-Identifier: BSD-2-Clause-Patent
// gpu_submit_gap.py extracts the generated Publish.cpp branch and dispatch.
// The ring, clock, publication lock and XNU queue are deterministic fixtures.
#include <cassert>
#include <cstdio>
#include <initializer_list>
#include "GaokunCache.h"
#include "GaokunGpuIfpc.h"
#include "GaokunPerProcPace.h"

using event_t = uint32_t *;
enum { THREAD_UNINT, THREAD_WAITING, THREAD_AWAKENED, THREAD_TIMED_OUT, NSEC_PER_USEC=1000 };
constexpr int kIOReturnSuccess=0, kIOReturnNotReady=9;
constexpr unsigned NativeAdrenoMethodSubmit=5, budget=gkpace::kForeignBudgetUs;
enum Scenario { Mixed, Deadline, Frozen, Closed, Early, ExpiredClose, ExpiredRollback };
Scenario scenario;
uint64_t nowUs;
uint32_t gaokun_scan_waiter;
unsigned gap, registrations, blocks, wakes, cancels, calls, polls, slice, excess;
bool locked, delivered;
// Deliberately use a different origin and scale from the owner clock.
uint64_t mach_absolute_time() { return 900000000000ULL+nowUs*24; }
void absolutetime_to_nanoseconds(uint64_t ticks,uint64_t *ns) { *ns=ticks*1000/24; }
event_t queued;
bool preemption_enabled() { return true; }
bool ml_get_interrupts_enabled() { return true; }
bool ml_at_interrupt_context() { return false; }
int current_thread() { return 1; }
int assert_wait_timeout(event_t, int, unsigned, unsigned);
int thread_block(void *);
void clear_wait(int thread,int rc) {
    assert(thread==1 && rc==THREAD_AWAKENED && queued);
    queued=nullptr;
    ++cancels;
}
void thread_wakeup(event_t e) {
    assert(e==queued && !locked);
    delivered=true;
    ++wakes;
}
#include "GaokunWait.inc"

struct Ring {
    // Four occupied fixture slots. Hardware capacity is not inferred here.
    uint32_t done=100, tail=104;
    bool poisoned() { assert(locked); return false; }
    uint32_t lastSubmitted() { assert(locked); return tail; }
    int fenceValue(uint32_t *v) {
        ++polls;
        assert(locked && polls<300);
        *v=done;
        return kIOReturnSuccess;
    }
} ring;
struct Clock {
    uint64_t (*now_us)(void *)=[](void *) -> uint64_t {
        assert(locked);
        if(scenario==ExpiredRollback && nowUs>=budget)return 0;
        return 12345+nowUs;
    };
    void *cookie=nullptr;
};
struct Global { Ring *ring,*submit,*vm; Clock clock; int lock; } g{&ring,&ring,nullptr,{},1};
struct Core {
    int dispatch(unsigned,const void *,size_t,void *,size_t,Clock *) {
        assert(locked && ring.done==ring.tail);
        ++ring.tail;
        ++calls;
        return kIOReturnSuccess;
    }
} core;
struct Client {
    bool live_=true,draining_=false,perProc_=true;
    Ring *procVmObj_=nullptr;
    Core *core_=&core;
} client;
namespace gkcache {
bool beforeSubmit(unsigned,SubmitWait *) { assert(locked); return true; }
bool presentationReserved() { assert(locked); return false; }
}
void IOLockLock(int) { assert(!locked); locked=true; }
void IOLockUnlock(int) { assert(locked); locked=false; }
void gaokun_display_gate_released() {
    assert(!locked && !queued);
    if(scenario==Deadline && nowUs==budget-1000) {
        // Descheduled after unlocking. DMA completes with no separate IRQ.
        nowUs+=gap;
        ring.done=ring.tail;
    }
    if(scenario==Closed)client.draining_=true;
    if(scenario==ExpiredClose || scenario==ExpiredRollback) {
        assert(!nowUs);
        nowUs+=budget;
        ring.done=ring.tail;
        if(scenario==ExpiredClose)client.draining_=true;
    }
    if(scenario==Early) {
        ring.done=ring.tail;
        for(unsigned i=0;i<64;++i)signalFlush();
    }
}
int assert_wait_timeout(event_t e,int how,unsigned us,unsigned scale) {
    assert(!locked && !queued && e==&flushEpoch && how==THREAD_UNINT);
    assert(scale==1000 && us && us<=1000);
    queued=e;
    delivered=false;
    slice=us;
    ++registrations;
    const unsigned room=nowUs>=budget ? 0u : unsigned(budget-nowUs);
    if(us>room)excess+=us-room;
    if(scenario==Mixed && registrations==1) {
        // A fast completion frees one slot. A new job takes it as we park.
        ++ring.done;
        ++ring.tail;
        signalFlush();
    }
    return THREAD_WAITING;
}
int thread_block(void *) {
    ++blocks;
    assert(queued && !locked && blocks<=250);
    if(scenario==Mixed && blocks==2) {
        nowUs+=17;
        ring.done=104;
        for(unsigned i=0;i<32;++i)signalFlush();
    } else if(scenario==Mixed && blocks==3) {
        assert(ring.done+1==ring.tail);
        nowUs+=7;
        ring.done=ring.tail;
        signalFlush();
    } else if(scenario!=Frozen)nowUs+=slice;
    queued=nullptr;
    return delivered ? THREAD_AWAKENED : THREAD_TIMED_OUT;
}
int run(unsigned method,Scenario which,unsigned delay=0) {
    assert(!locked && !queued && !sleeping);
    scenario=which;
    gap=delay;
    nowUs=registrations=blocks=wakes=cancels=calls=polls=excess=0;
    client={};
    ring={};
    Client *connection=&client;
    const void *input=nullptr;
    void *output=nullptr;
    size_t input_size=0,output_size=0;
    int status=kIOReturnNotReady;
    IOLockLock(g.lock);
#include "dispatch.inc"
    IOLockUnlock(g.lock);
    assert(!queued && !sleeping && calls==unsigned(!status));
    return status;
}
void idleBoundary() {
    using namespace gaokun::ifpc;
    BurstLease lease{};
    lease.arm(0);
    unsigned sets=0,clears=0;
    auto set=[&] { ++sets; return OobSetOutcome{true,true,2,1}; };
    auto clear=[&] { ++clears; return true; };
    // Replay both orders under the lease lock. No hardware accesses.
    const auto tick=kIdleHoldoffNs;
    assert(lease.acquire(tick,set));
    assert(!lease.tryIdleRelease(tick,false,true,clear));
    lease.releaseRef(tick);
    assert(!lease.tryIdleRelease(2*tick,false,false,clear));
    assert(!sets && !clears && lease.tryIdleRelease(2*tick,false,true,clear));
    assert(lease.acquire(2*tick,set) && sets==1 && clears==1 && lease.oobHeld);
    lease.releaseRef(2*tick+2000);
    assert(!lease.tryIdleRelease(2*tick+2000,false,true,clear));
    assert(!lease.activeUsers && lease.sets==1 && lease.clears==1);
}
int main(int argc,char **) {
    idleBoundary();
    const bool reproduce=argc==2;
    unsigned mismatches=0;
    for(unsigned method:{NativeAdrenoMethodSubmit,gkcache::method,gkcache::flexMethod}) {
        flushEpoch=UINT32_MAX;
        assert(run(method,Mixed)==0 && ring.tail==106 && ring.done==105);
        assert(nowUs==1024 && polls==5 && registrations==4 && cancels==1);
        assert(blocks==3 && wakes==3 && gaokun_flush_epoch()==33);
        assert(run(method,Early)==0 && !registrations && !blocks && !wakes && polls==2);
        assert(run(method,Closed)==kIOReturnNotReady && blocks==1 && !calls);
        assert(run(method,Frozen)==kIOReturnNotReady && blocks==250 && !calls);
        for(auto which:{ExpiredClose,ExpiredRollback}) {
            assert(run(method,which)==kIOReturnNotReady && !calls);
            if(blocks!=unsigned(reproduce) || registrations!=blocks ||
               nowUs!=budget+1000u*unsigned(reproduce) || excess!=1000u*unsigned(reproduce))
                ++mismatches;
        }
        for(unsigned delay:{0u,1u,999u,1000u,1001u}) {
            assert(run(method,Deadline,delay)==0);
            const unsigned wanted=reproduce ? (delay<1000 ? delay : 1000u) : 0u;
            const unsigned total=budget+(delay>1000 ? delay-1000 : 0)+wanted;
            const unsigned expectedBlocks=(!reproduce && delay>=1000) ? 249 : 250;
            if(excess!=wanted || nowUs!=total || blocks!=expectedBlocks)++mismatches;
            if(method==NativeAdrenoMethodSubmit)
                std::printf("unlock_gap_us=%u elapsed_us=%llu blocks=%u excess_requested_us=%u\n",
                            delay,(unsigned long long)nowUs,blocks,excess);
        }
    }
    std::printf("3 methods, mixed FIFO/close/frozen clock, idle orderings, deadline mismatches=%u\n",
                mismatches);
    return mismatches ? 1 : 0;
}
