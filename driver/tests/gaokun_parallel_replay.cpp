// SPDX-License-Identifier: BSD-2-Clause-Patent
// Built by test_gaokun_parallel.py. No wall-clock delays select a schedule.
#include "../board/gaokun3/display/GaokunParallel.h"
#include <atomic>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <future>
#include <mutex>
#include <thread>
#include <vector>

#define CHECK(expr) do { if (!(expr)) { \
    std::fprintf(stderr, "line %d: %s\n", __LINE__, #expr); std::_Exit(1); \
} } while (0)

using IOLock = std::mutex;
using Lock = std::unique_lock<IOLock>;
using thread_t = void *;
using wait_result_t = int;
constexpr int THREAD_UNINT = 0, KERN_SUCCESS = 0, kGaokunPriFrameWorker = 37;
static IOLock mutex;
static std::condition_variable jobs, joins, changed;
static bool stopping;
static unsigned limit, attempts, joinSleeps;
static std::vector<std::thread> threads;
static std::promise<void> launch;
static thread_local unsigned helperId;
static std::atomic<unsigned> helperBarriers{0};
static std::atomic<bool> pendingBarrier[4]{}; // Caller at 0, helpers at 1..3.
static bool holdLastBarrier, lastAtBarrier;
struct StopWorker {};

static void hostBarrier() {
    if (helperId && helperId == limit) {
        Lock lk(mutex);
        if (holdLastBarrier) {
            lastAtBarrier = true;
            changed.notify_all();
            changed.wait(lk, [] { return !holdLastBarrier; });
        }
    }
    std::atomic_thread_fence(std::memory_order_seq_cst);
    pendingBarrier[helperId] = false;
    if (helperId) ++helperBarriers;
}

static int kernel_thread_start_priority(void (*entry)(void *, wait_result_t), void *arg,
                                        int, thread_t *) {
    if (++attempts > limit) return 1;
    static auto ready = launch.get_future().share();
    threads.emplace_back([entry, arg, id = attempts] {
        helperId = id;
        ready.wait();
        try { entry(arg, 0); } catch (StopWorker &) {}
    });
    return KERN_SUCCESS;
}

static void thread_deallocate(thread_t) {}
static thread_t current_thread() { return nullptr; }
static void thread_set_thread_name(thread_t, const char *) {}
static bool preemption_enabled() { return true; }
static bool ml_get_interrupts_enabled() { return true; }
static bool ml_at_interrupt_context() { return false; }
static void PE_parse_boot_argn(const char *, unsigned *, size_t) {}
#define GK_BOOT_ARG(name, value, size) (*(value) = 5u)
extern "C" bool gaokun_perproc_active() { return false; }
static IOLock *IOLockAlloc() { return &mutex; }
static void IOLockLock(IOLock *m) { m->lock(); }
static void IOLockUnlock(IOLock *m) { m->unlock(); }
static bool IOLockTryLock(IOLock *m) { return m->try_lock(); }
static void IOLockSleep(IOLock *, void *, int);
static void IOLockWakeup(IOLock *, void *, bool);

#include "pool.inc"

static void IOLockSleep(IOLock *m, void *event, int) {
    Lock lk(*m, std::adopt_lock);
    if (event == &pool.job) {
        changed.notify_all();
        jobs.wait(lk);
        if (stopping) throw StopWorker{}; // Test-only exit from the idle loop.
    } else {
        CHECK(event == &pool.active);
        ++joinSleeps;
        changed.notify_all();
        joins.wait(lk);
    }
    lk.release(); // IOLockSleep returns with the caller's lock held.
}

static void IOLockWakeup(IOLock *, void *event, bool one) {
    CHECK(event == &pool.job || event == &pool.active);
    auto &cv = event == &pool.job ? jobs : joins;
    if (one) cv.notify_one(); else cv.notify_all();
}

struct Batch {
    std::atomic<unsigned> visits[gkParallelMaxSlices]{}, completed{0};
    std::promise<void> entered;
    bool controlled = false, resumeCaller = false;
    unsigned parked = 0, released = 0;

    void operator()(unsigned i) {
        CHECK(i < gkParallelMaxSlices && visits[i]++ == 0);
        if (controlled) {
            Lock lk(mutex);
            if (helperId > released) {
                ++parked;
                changed.notify_all();
                changed.wait(lk, [&] { return helperId <= released; });
            } else if (!helperId && !resumeCaller) {
                entered.set_value();
                changed.wait(lk, [&] { return resumeCaller; });
            }
            pendingBarrier[helperId] = true;
        }
        ++completed;
    }

    void verify(unsigned count) {
        CHECK(completed == count);
        for (unsigned i = 0; i < count; ++i) CHECK(visits[i] == 1);
    }
};

static void fallback(unsigned phase) {
    Batch b;
    CHECK(!gaokunParallel(phase, 4, b));
    CHECK(b.completed == 0);
    for (unsigned i = 0; i < 4; ++i) b(i);
    b.verify(4);
}

// First generation: caller closes admission before the last helper completes.
// Next generation: every helper finishes while the job is still published.
static void replay(bool callerFirst) {
    Batch b;
    b.controlled = true;
    const unsigned prior = helperBarriers.load();
    std::atomic<bool> returned{false};
    std::thread caller([&] {
        CHECK(gaokunParallel(GkImport, 4, b));
        returned = true;
        b.verify(4);
        for (auto &pending : pendingBarrier) CHECK(!pending);
    });
    b.entered.get_future().wait();
    if (callerFirst) launch.set_value(); // Workers missed both initial wakeups.
    Lock lk(mutex);
    changed.wait(lk, [&] { return b.parked == limit; });
    CHECK(pool.busy && pool.job && pool.active == limit);
    // Force a try-lock miss, then force busy fallback with the lock available.
    std::thread locked([] { fallback(GkAcquire); });
    locked.join();
    lk.unlock();
    fallback(GkImport);
    fallback(GkFlush);
    lk.lock();
    if (callerFirst) {
        b.resumeCaller = true;
        changed.notify_all();
        changed.wait(lk, [] { return joinSleeps != 0; });
        CHECK(!pool.job && pool.busy && pool.active == limit && !returned);
        const unsigned waits = joinSleeps;
        joins.notify_one(); // A wake without progress must recheck active.
        changed.wait(lk, [&] { return joinSleeps != waits; });
        b.released = limit - 1;
        changed.notify_all();
        changed.wait(lk, [] { return pool.active == 1; });
        CHECK(!returned && pool.busy && b.completed == 3);
        lk.unlock();
        fallback(GkAcquire);
        CHECK(!gaokun_parallel_frame_imports(false));
        fallback(GkImport);
        lk.lock();
        // All callbacks can finish while one CPU still owes its barrier.
        holdLastBarrier = true;
        b.released = limit;
        changed.notify_all();
        changed.wait(lk, [] { return lastAtBarrier; });
        CHECK(b.completed == 4 && pendingBarrier[limit] && !returned);
        CHECK(!pool.job && pool.busy && pool.active == 1);
        lk.unlock();
        fallback(GkAcquire);
        lk.lock();
        holdLastBarrier = false;
    } else {
        b.released = limit;
        changed.notify_all();
        changed.wait(lk, [] { return pool.active == 0; });
        CHECK(pool.job && pool.busy && !returned && b.completed == 3);
        b.resumeCaller = true;
    }
    changed.notify_all();
    lk.unlock();
    caller.join();
    CHECK(returned && helperBarriers == prior + limit);
    lk.lock();
    CHECK(!pool.busy && !pool.job && !pool.active);
    CHECK(gaokun_parallel_frame_imports(true));
}

int main(int argc, char **argv) {
    CHECK(argc == 2);
    limit = unsigned(std::atoi(argv[1]));
    CHECK(limit <= 3);
    gaokun_parallel_start();
    CHECK(workers == limit && attempts == (limit == 3 ? 3 : limit + 1));
    CHECK(gaokun_parallel_frame_imports(true) == (limit != 0));
    if (!limit) {
        fallback(GkImport);
        fallback(GkAcquire);
        CHECK(!pool.epoch && !get(flags));
        std::puts("PASS pool replay with no workers");
        return 0;
    }
    Batch solo;
    CHECK(gaokunParallel(GkImport, gkParallelMaxSlices, solo));
    solo.verify(gkParallelMaxSlices);
    CHECK(!helperBarriers && !get(helped[GkImport]));
    replay(true);
    replay(false);
    CHECK(get(calls[GkImport]) == 3 && get(helped[GkImport]) == 2);
    CHECK(get(overlap) == 8);
    {
        Lock lk(mutex);
        stopping = true;
        jobs.notify_all();
    }
    for (auto &t : threads) t.join();
    std::printf("PASS pool replay with %u worker(s)\n", limit);
}
