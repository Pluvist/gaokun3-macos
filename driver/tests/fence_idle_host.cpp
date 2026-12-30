// SPDX-License-Identifier: BSD-2-Clause-Patent
// See fence_idle_host.py. Inject an event on either side of wait registration.
#include "GaokunPresentProof.h"
#include "GaokunPerProcPace.h"
#include <cassert>
#include <cstdio>

namespace {
using event_t = uint32_t *;
enum { THREAD_UNINT, THREAD_WAITING, THREAD_AWAKENED, THREAD_TIMED_OUT, THREAD_INTERRUPTED };
constexpr unsigned NSEC_PER_USEC=1000;
bool preempt=true, interrupts=true, inIrq=false;
bool preemption_enabled() {return preempt;}
bool ml_get_interrupts_enabled() {return interrupts;}
bool ml_at_interrupt_context() {return inIrq;}
int current_thread() {return 1;}

enum Step { Timeout, BeforeRegister, AtRegister, AtBlock, Reject, Interrupt };
Step step;
event_t waiting;
bool delivered;
unsigned registrations, clears, blocks, wakes, slice;
void notify(event_t);
void thread_wakeup(event_t event) {
    // A notification before the wait is queued leaves no pending wakeup.
    if(!waiting) {
        assert(step==BeforeRegister);
        return;
    }
    assert(event==waiting);
    delivered=true;
    ++wakes;
}
int assert_wait_timeout(event_t event,int how,unsigned us,unsigned scale) {
    assert(!waiting && how==THREAD_UNINT && scale==NSEC_PER_USEC);
    ++registrations;
    slice=us;
    if(step==Reject)return THREAD_INTERRUPTED;
    if(step==BeforeRegister)notify(event);
    delivered=false;
    waiting=event;
    if(step==AtRegister)notify(event);
    return THREAD_WAITING;
}
void clear_wait(int thread,int result) {
    assert(waiting && thread==current_thread() && result==THREAD_AWAKENED);
    ++clears;
    waiting=nullptr;
}
int thread_block(void *) {
    assert(waiting);
    ++blocks;
    if(step==AtBlock)notify(waiting);
    waiting=nullptr;
    return delivered?THREAD_AWAKENED:step==Interrupt?THREAD_INTERRUPTED:THREAD_TIMED_OUT;
}
}

#include "GaokunWait.inc"

namespace {
uint32_t ticket;
void notify(event_t event) {
    if(event==&flushEpoch) {
        assert(sleeping==1);
        signalFlush();
    } else {
        assert(event==&ticket && !sleeping);
        __atomic_store_n(&ticket,0u,__ATOMIC_RELEASE);
        gaokun_rotation_wake(&ticket);
    }
}
void reset(Step next=Timeout) {
    assert(!waiting && !sleeping);
    registrations=clears=blocks=wakes=slice=0;
    step=next;
    ticket=7;
}

// A single early IRQ must not cause a string of immediate retries. Even
// repeated IRQs must respect the submitter's original, absolute budget.
void checkPacing(bool burst) {
    reset();
    const unsigned budget=burst?17:2001;
    uint64_t now=1;
    unsigned polls=0;
    const auto probe=[&](uint32_t &epoch,uint32_t remaining) {
        assert(remaining && remaining==budget-(now-1));
        ++polls;
        assert(polls<=budget);
        epoch=gaokun_flush_epoch();
        return gkpace::Probe::Busy;
    };
    const auto pause=[&](uint32_t epoch,unsigned left) {
        if(burst || polls==1)signalFlush();
        if(burst)++now;
        const auto before=blocks;
        const bool ok=gaokun_await_flush(epoch,left);
        if(blocks!=before)now+=slice;
        return ok;
    };
    const auto result=gkpace::throttleForeign([&]{return now;},probe,pause,budget);
    assert(result.status==gkpace::Status::BudgetExhausted && now==1u+budget);
    if(burst)assert(!blocks && polls==budget);
    else assert(blocks==3 && slice==1 && polls==4);
    assert(!waiting && !sleeping);
}
}

int main() {
    // The IRQ or handoff changed between the locked poll and dropping the gate.
    reset();
    flushEpoch=UINT32_MAX;
    for(unsigned i=0;i<1000;++i) {
        const auto epoch=gaokun_flush_epoch();
        signalFlush();
        assert(gaokun_await_flush(epoch,1000));
        assert(gaokun_wait_rotation(&ticket,6,1000));
    }
    std::printf("2000 early events: registrations=%u clears=%u blocks=%u\n",
                registrations,clears,blocks);
    assert(registrations==(BASELINE?2000u:0u) && clears==registrations);
    assert(!blocks && !wakes && raceCount==1000 && !wakeCount && !elapsedCount);

    // Eligibility must win over a stale hint. No zero deadline may be
    // treated as a successful wait, even when the ticket has changed.
    reset();
    const auto stale=gaokun_flush_epoch()-1u;
    assert(!gaokun_await_flush(stale,0) && !gaokun_wait_rotation(&ticket,6,0));
    interrupts=false;
    assert(!gaokun_await_flush(stale,1) && !gaokun_wait_rotation(&ticket,6,1));
    interrupts=true;
    assert(!registrations && raceCount==1000);
    for(int rotation=0;rotation<2;++rotation) {
        auto wait=[&](unsigned left) {
            return rotation?gaokun_wait_rotation(&ticket,7,left):
                            gaokun_await_flush(gaokun_flush_epoch(),left);
        };
        reset();
        assert(!wait(0));
        preempt=false;assert(!wait(1));preempt=true;
        interrupts=false;assert(!wait(1));interrupts=true;
        assert(!registrations);
        inIrq=true;
        assert(wait(1)==bool(BASELINE && !rotation));
        inIrq=false;
        reset(BeforeRegister);
        assert(wait(1) && registrations==1 && !wakes && clears==1 && !blocks);
        reset(AtRegister);
        assert(wait(50) && registrations==1 && wakes==1 && clears==1 && !blocks);
        reset(AtBlock);
        assert(wait(50) && registrations==1 && wakes==1 && !clears && blocks==1);
        reset(Reject);
        assert(!wait(50) && registrations==1 && !blocks && !clears);
        reset(Interrupt);
        assert(!wait(50) && blocks==1 && !clears);
        reset();
        assert(wait(17) && slice==17);
        assert(wait(UINT32_MAX) && slice==1000 && registrations==2 && blocks==2);
    }
    reset();
    assert(wakeCount==1 && elapsedCount==(BASELINE?3u:2u) && raceCount==1002);
    assert(gaokun_await_flush(gaokun_flush_epoch(),1ULL<<32) && slice==1000 && blocks==1);
    reset();

    // A flush is a hint. The actual scan owner must sample the DMA word
    // again, even if the first IRQ arrived before registration.
    gkproof::ScanFence scan{};
    uint32_t producer=7,epoch=0;
    unsigned polls=0;
    auto poll=[&](uint32_t &seen) {
        epoch=gaokun_flush_epoch();
        seen=++polls==3 ? 8 : 7;
        return true;
    };
    auto pause=[&](unsigned left) {
        assert(scan.active()==8 && producer==7);
        if(polls==1)signalFlush();
        return gaokun_await_flush(epoch,left);
    };
    assert(scan.follow(producer,8,[]{return 1u;},poll,pause));
    assert(polls==3 && producer==8 && !scan.active() && blocks==1);
    assert(!waiting && !sleeping);
    checkPacing(false);
    checkPacing(true);
}
