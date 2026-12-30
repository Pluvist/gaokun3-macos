// SPDX-License-Identifier: BSD-2-Clause-Patent
// Backpressure for per-process (non-compositor) GPU submissions on the single
// non-preemptive Adreno 690 CP FIFO ring.
//
// Without a depth limit, a heavy WebGL/Metal app can enqueue several tens of
// milliseconds of work ahead of WindowServer, exhausting LivePanel::catchUp()'s
// 32 ms ScanFence budget and starving desktop presentation until the app exits.
// Keeping per-process submissions behind an idle ring bounds FIFO latency to at
// most one foreign job while still letting the CPU encode frame N+1 during
// frame N and never throttling the compositor itself.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace gkpace {

// Upper bound on a single per-process backpressure wait so a wedged GPU ring
// can never hang a submitter indefinitely (WaitFence / ring poison handle it).
constexpr uint32_t kForeignBudgetUs = 250000u;

// A flush IRQ racing wait registration can return in the same microsecond.
// Allow a full budget's worth of 1 ms wait slices even on a frozen tick.
// This is a fault limit only. Real elapsed time still bounds healthy waits.
constexpr unsigned kStalledWakeLimit = kForeignBudgetUs / 1000u;

inline bool fencePassed(uint32_t observed, uint32_t target) {
    return static_cast<int32_t>(observed - target) >= 0;
}

inline bool ringBusy(uint32_t observed, uint32_t submitted) {
    return submitted != 0u && !fencePassed(observed, submitted);
}

inline uint32_t waitLeftUs(uint64_t arrival, uint64_t now,
                           uint32_t budget = kForeignBudgetUs) {
    if (!budget || now < arrival || now - arrival >= budget) return 0u;
    return budget - static_cast<uint32_t>(now - arrival);
}

enum class Probe : uint8_t { Idle, Busy, Abort, Retry };
enum class Status : uint8_t { Idle, BudgetExhausted, CannotSleep, Aborted };

struct Result {
    Status status = Status::Idle;
    unsigned sleeps = 0u;
};

// Called with g.lock held.
// - busy(epoch, leftUs) checks connection/ring/submit/VM health, yields to any active
//   display handoff/scanFence (beforeSubmit), rechecks health, captures the
//   flush epoch BEFORE sampling the hardware fence, and returns:
//     Probe::Idle  - healthy and no uncompleted ring work ahead
//     Probe::Busy  - healthy and ring work still in flight (epoch populated)
//     Probe::Retry - a display wait yielded to a replacement ticket. Recheck
//                    the deadline and wait on its channel, not a flush IRQ.
//     Probe::Abort - connection closing/draining, ring/submit/VM poisoned, or
//                    fence read failed; caller must NOT dispatch.
// - pause(epoch, leftUs) drops g.lock, notifies display gate waiters, sleeps
//   bounded by leftUs on the flush epoch, reacquires g.lock, and returns false
//   only if the caller cannot sleep.
// The deadline is captured BEFORE the first busy() call so any display wait
// inside beforeSubmit() counts against the same budget, and re-checked after
// each pause() before starting another blocking busy()/beforeSubmit() probe.
//
// Escape-hatch contract for callers:
// - Status::Aborted: connection closing/draining, ring/submit/VM poisoned,
//   fence read failed or ring clock regressed/stalled ->
//   caller MUST NOT dispatch (return kIOReturnNotReady).
// - Status::BudgetExhausted / Status::CannotSleep: the one-foreign-job FIFO
//   bound relinquishes after kForeignBudgetUs (or in a non-sleepable context)
//   so a wedged/stalled ring cannot livelock callers; the caller still rechecks
//   connection lifetime, poison and display ownership under g.lock before
//   core_->dispatch().
template <class Clock, class Busy, class Pause>
inline Result throttleForeign(Clock now, Busy busy, Pause pause,
                              uint32_t budget = kForeignBudgetUs) {
    const uint64_t arrival = now();
    uint32_t epoch = 0u;
    Probe probe = busy(epoch, budget);
    uint64_t previous = arrival;
    unsigned sleeps = 0u, stalled = 0u;
    for (;;) {
        if (probe == Probe::Abort) return {Status::Aborted, sleeps};
        if (probe == Probe::Idle) return {Status::Idle, sleeps};
        if (!budget) return {Status::BudgetExhausted, sleeps};
        // The owner clock can return zero on an IRQ fault. A rollback is
        // neither a fresh budget nor permission to dispatch past a busy ring.
        const uint64_t before = now();
        if (before < previous) return {Status::Aborted, sleeps};
        const uint32_t left = waitLeftUs(arrival, before, budget);
        if (!left) return {Status::BudgetExhausted, sleeps};
        // Even an interrupted wait dropped and reacquired the lock. Check
        // the clock before allowing the CannotSleep dispatch escape hatch.
        const bool retry = probe == Probe::Retry;
        const bool slept = !retry && pause(epoch, left);
        if (slept) ++sleeps;
        const uint64_t resumed = retry ? before : now();
        if (resumed < before) return {Status::Aborted, sleeps};
        if (!retry && !slept) return {Status::CannotSleep, sleeps};
        // Do not start another blocking busy()/beforeSubmit() once budget is spent.
        if (!waitLeftUs(arrival, resumed, budget)) return {Status::BudgetExhausted, sleeps};
        stalled = resumed == previous ? stalled + 1u : 0u;
        if (stalled >= kStalledWakeLimit) return {Status::Aborted, sleeps};
        previous = resumed;
        probe = busy(epoch, waitLeftUs(arrival, resumed, budget));
    }
}

} // namespace gkpace
