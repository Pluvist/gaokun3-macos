// SPDX-License-Identifier: BSD-2-Clause-Patent
// CACHE_FLUSH_TS only signals progress. WaitFence always rechecks the CP
// timestamp and takes the normal Submit::wait path for reference retirement.
#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <kern/cpu_data.h>
#include <IOKit/IOLib.h>
// Standalone scheduler replays have neither a Mach clock nor a DMA page.
#if defined(KERNEL)
#include <mach/mach_time.h>
#include "GaokunGpuAppUsage.h"
#endif
#if GK3_DISPLAY_IRQ
#include "GaokunDisplayWake.inc"
#endif

namespace {
uint32_t flushEpoch, sleeping, wakePending, wakeCount, elapsedCount, raceCount;
#if defined(KERNEL)
uint64_t flushLastTicks;
const volatile uint32_t *flushFenceWord;
gaokun::appusage::CompletionLog flushCompletionLog{};
#endif
bool canAwaitFlush() {
    return preemption_enabled() && ml_get_interrupts_enabled() && !ml_at_interrupt_context();
}
void signalFlush() {
#if defined(KERNEL)
    const uint64_t ticks = mach_absolute_time();
    __atomic_store_n(&flushLastTicks, ticks, __ATOMIC_RELEASE);
    const volatile uint32_t *fw = __atomic_load_n(&flushFenceWord, __ATOMIC_ACQUIRE);
    if (fw) {
#if defined(__aarch64__)
        __asm__ volatile("dsb ld" ::: "memory");
#else
        __atomic_thread_fence(__ATOMIC_SEQ_CST); // Host replay with a CPU-owned word.
#endif
        const uint32_t doneFence = *fw;
        if (doneFence) flushCompletionLog.record(doneFence, ticks);
    }
#endif
    // Publish the completion before notifying either consumer. Pair with
    // the waiter's SC registration and recheck even when no wake is due.
    __atomic_add_fetch(&flushEpoch,1u,__ATOMIC_SEQ_CST);
#if GK3_DISPLAY_IRQ
    signalPanel(false);
#endif
    // thread_wakeup covers the entire wait queue. Until another waiter
    // registers, later IRQs only need to publish progress to pollers.
    if(__atomic_load_n(&sleeping,__ATOMIC_SEQ_CST) &&
       __atomic_load_n(&wakePending,__ATOMIC_SEQ_CST) &&
       __atomic_exchange_n(&wakePending,0u,__ATOMIC_SEQ_CST))
        thread_wakeup(reinterpret_cast<event_t>(&flushEpoch));
}
}
extern "C" uint32_t gaokun_flush_epoch(void);
#if defined(KERNEL)
extern "C" uint64_t gaokun_flush_last_ticks(void);
extern "C" void gaokun_flush_set_fence_word(const volatile uint32_t *);
extern "C" bool gaokun_flush_lookup_fence(uint32_t, uint32_t *, uint64_t *);
extern "C" uint64_t gaokun_flush_last_ticks(void) {
    return __atomic_load_n(&flushLastTicks, __ATOMIC_ACQUIRE);
}
extern "C" void gaokun_flush_set_fence_word(const volatile uint32_t *ptr) {
    __atomic_store_n(&flushFenceWord, ptr, __ATOMIC_RELEASE);
}
extern "C" bool gaokun_flush_lookup_fence(uint32_t targetFence, uint32_t *outRecFence, uint64_t *outTicks) {
    uint32_t rec = 0u;
    uint64_t ticks = 0ULL;
    if (!flushCompletionLog.lookupUpperBound(targetFence, rec, ticks)) return false;
    if (outRecFence) *outRecFence = rec;
    if (outTicks) *outTicks = ticks;
    return true;
}
#endif
#if GK3_MAIN
extern "C" bool gaokun_can_await_flush(void);
extern "C" bool gaokun_can_await_flush(void) {
    return canAwaitFlush();
}
// Same register/recheck protocol as WaitFence. A rotation being *queued*
// has no completion IRQ. Use a distinct wait channel, leaving the display
// IRQ watcher and the actual CP completion epoch untouched.
extern "C" void gaokun_rotation_wake(uint32_t *);
extern "C" bool gaokun_wait_rotation(uint32_t *,uint32_t,uint32_t);
#if GK3_DISPLAY_IRQ
// The scan hint is shared by the display reader and yielding submitters.
// Order both clear paths against registration and the final ticket check:
// either the waker sees a waiter or that waiter observes the cleared hint.
static uint32_t scanSleepers;
#endif
extern "C" void gaokun_rotation_wake(uint32_t *ticket) {
#if GK3_DISPLAY_IRQ
    if(ticket==&gaokun_scan_waiter && !__atomic_load_n(&scanSleepers,__ATOMIC_SEQ_CST))return;
#endif
    thread_wakeup(reinterpret_cast<event_t>(ticket));
}
static bool waitRotationSlice(uint32_t *ticket,uint32_t expected,uint32_t left,unsigned *spare,
                              unsigned limit=1000u) {
    if(!left || !gaokun_can_await_flush())return false;
    // The handoff may already have changed while dropping the submit lock.
    if(__atomic_load_n(ticket,__ATOMIC_ACQUIRE)!=expected)return true;
    const auto slice=left<limit?left:limit;
    if(assert_wait_timeout(reinterpret_cast<event_t>(ticket),THREAD_UNINT,
              slice,NSEC_PER_USEC)!=THREAD_WAITING)return false;
#if GK3_DISPLAY_IRQ
    const bool scan=ticket==&gaokun_scan_waiter;
    if(scan)__atomic_add_fetch(&scanSleepers,1u,__ATOMIC_SEQ_CST);
#endif
    const bool changed=__atomic_load_n(ticket,__ATOMIC_SEQ_CST)!=expected;
    if(changed)clear_wait(current_thread(),THREAD_AWAKENED);
    const auto rc=changed?THREAD_AWAKENED:thread_block(nullptr);
#if GK3_DISPLAY_IRQ
    if(scan)__atomic_sub_fetch(&scanSleepers,1u,__ATOMIC_SEQ_CST);
#endif
    if(spare && rc==THREAD_TIMED_OUT)*spare-=slice;
    return rc==THREAD_AWAKENED || rc==THREAD_TIMED_OUT;
}
extern "C" bool gaokun_wait_rotation(uint32_t *ticket,uint32_t expected,uint32_t left) {
    return waitRotationSlice(ticket,expected,left,nullptr);
}
// Only for a registered ScanFence or Handoff waiter. Both owners publish
// the cleared ticket and wake on release. Keep a bounded health recheck
// within a quarter of a 60 Hz frame even if the owner stalls.
extern "C" bool gaokun_wait_ordered(uint32_t *,uint32_t,unsigned,unsigned *);
extern "C" bool gaokun_wait_ordered(uint32_t *ticket,uint32_t expected,unsigned left,unsigned *spare) {
    if(left>*spare)left=*spare;
    return waitRotationSlice(ticket,expected,left,spare,4000u);
}
#endif
extern "C" bool gaokun_await_flush(uint32_t,uint64_t);
extern "C" void gaokun_wait_sample(char *,size_t);
extern "C" uint32_t gaokun_flush_epoch(void) {
    return __atomic_load_n(&flushEpoch,__ATOMIC_ACQUIRE);
}
static bool waitFlushSlice(uint32_t prior,uint64_t remainingUs,unsigned *spare) {
    if(!remainingUs || !canAwaitFlush())return false;
    // An IRQ since the locked poll already warrants another poll. Avoid
    // registering and immediately cancelling a wait in that case. Keep the
    // second check below for an IRQ racing registration itself.
    if(gaokun_flush_epoch()!=prior) {
        __atomic_add_fetch(&raceCount,1u,__ATOMIC_RELAXED);
        return true;
    }
    // The CP can coalesce events. Bound each sleep by both the caller's
    // unspent budget and one millisecond. Never sleep under the submit lock.
    const uint32_t slice=remainingUs<1000?uint32_t(remainingUs):1000u;
    // Order publication and the post-registration checks against the IRQ's
    // epoch increment and sleeper test. Neither side may miss the other.
    __atomic_store_n(&wakePending,1u,__ATOMIC_SEQ_CST);
    __atomic_add_fetch(&sleeping,1u,__ATOMIC_SEQ_CST);
    auto rc=assert_wait_timeout(reinterpret_cast<event_t>(&flushEpoch),THREAD_UNINT,
                                slice,NSEC_PER_USEC);
    if(rc==THREAD_WAITING) {
        // An older IRQ can publish its epoch, stall on the panel lock, then
        // consume our wake before we join the queue. Re-poll in that case
        // even if the caller already sampled that IRQ's epoch.
        if(__atomic_load_n(&flushEpoch,__ATOMIC_SEQ_CST)!=prior ||
           !__atomic_load_n(&wakePending,__ATOMIC_SEQ_CST)) {
            clear_wait(current_thread(),THREAD_AWAKENED);
            __atomic_add_fetch(&raceCount,1u,__ATOMIC_RELAXED);
            rc=THREAD_AWAKENED;
        } else {
            rc=thread_block(nullptr);
            if(spare && rc==THREAD_TIMED_OUT)*spare-=slice;
            if(rc==THREAD_AWAKENED)__atomic_add_fetch(&wakeCount,1u,__ATOMIC_RELAXED);
            if(rc==THREAD_TIMED_OUT)__atomic_add_fetch(&elapsedCount,1u,__ATOMIC_RELAXED);
        }
    }
    __atomic_sub_fetch(&sleeping,1u,__ATOMIC_RELEASE);
    return rc==THREAD_AWAKENED || rc==THREAD_TIMED_OUT;
}
extern "C" bool gaokun_await_flush(uint32_t prior,uint64_t remainingUs) {
    return waitFlushSlice(prior,remainingUs,nullptr);
}
#if GK3_MAIN
// A second limit for a stalled caller clock. Only actual XNU timeouts
// spend this allowance. A racing or early IRQ may cost no time at all.
extern "C" bool gaokun_wait_slice(uint32_t *,uint32_t,unsigned,unsigned *);
extern "C" bool gaokun_wait_slice(uint32_t *ticket,uint32_t expected,unsigned left,unsigned *spare) {
    if(left>*spare)left=*spare;
    return ticket?waitRotationSlice(ticket,expected,left,spare):waitFlushSlice(expected,left,spare);
}
#endif
extern "C" void gaokun_wait_sample(char *row,size_t length) {
    snprintf(row,length,"GPU flushIRQ=%u wakes=%u expired=%u races=%u",gaokun_flush_epoch(),
        __atomic_load_n(&wakeCount,__ATOMIC_RELAXED),__atomic_load_n(&elapsedCount,__ATOMIC_RELAXED),
        __atomic_load_n(&raceCount,__ATOMIC_RELAXED));
}
