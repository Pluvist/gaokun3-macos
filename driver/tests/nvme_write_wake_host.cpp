// SPDX-License-Identifier: BSD-2-Clause-Patent
// Queue 1 writes and synchronous barriers while queue 2 records a session sample.
#define GK3_SHARED_APFS 1
#include <IOKit/IOLib.h>
#include <cassert>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <future>
#include <mutex>
#include <set>
#include <thread>
#include "GaokunBootLog.h"

using namespace std::chrono_literals;
// The worker and each synchronous barrier sleep on distinct IOLock events.
struct IOLock {
    std::mutex mu;
    std::condition_variable cv;
    std::set<void *> waiting;
    unsigned wakes = 0;
    void await(unsigned n) {
        std::unique_lock<std::mutex> lk(mu);
        assert(cv.wait_for(lk, 5s, [&] { return waiting.size() == n; }));
    }
};
enum { THREAD_UNINT = 0 };
static IOLock *IOLockAlloc() { return new IOLock; }
static void IOLockFree(IOLock *l) { assert(l->waiting.empty()); delete l; }
static void IOLockLock(IOLock *l) { l->mu.lock(); }
static void IOLockUnlock(IOLock *l) { l->mu.unlock(); }
static void IOLockSleep(IOLock *l, void *ev, int) {
    std::unique_lock<std::mutex> lk(l->mu, std::adopt_lock);
    assert(l->waiting.insert(ev).second);
    l->cv.notify_all();
    assert(l->cv.wait_for(lk, 5s, [&] { return !l->waiting.count(ev); }));
    lk.release();
}
static void IOLockWakeup(IOLock *l, void *ev, bool) {
    assert(l->waiting.erase(ev) == 1);
    ++l->wakes;
    l->cv.notify_all();
}
static void *IOMalloc(size_t n) { return ::operator new(n); }
static void IOFree(void *p, size_t) { ::operator delete(p); }
#include "GaokunNvmeBlock.h"

namespace Log = GaokunNvme::Log;
enum class Cqe { Ready, Delayed, Missing, WrongCid, WrongSq, Error, WrongPhase };
struct Logger {
    uint32_t sq[256]{}, cq[64]{};
    Log::Record out{};
    Log::Journal journal{1, 1, 0x9000, 1, 0, sq, cq, &out, 2048};
    Cqe mode;
    unsigned resumeAt, limit, now = 0, polls = 0, submits = 0, acks = 0, preemptAt = 1;
    Logger(Cqe m, unsigned t, unsigned l) : mode(m), resumeAt(t), limit(l) {}
    uint64_t ms() {
        // The caller was preempted between sampling a stale CQ line and
        // checking its budget. Device data becomes visible at the next sync.
        if (polls == preemptAt && mode != Cqe::Ready) now = resumeAt;
        return now;
    }
    bool live() { return ms() < limit; }
    void sync(void *p, unsigned bytes) {
        const unsigned index = journal.submitted, slot = index & 15u;
        if (p != cq + 4 * (slot & ~3u)) return;
        assert(bytes == 64 && submits == acks + 1);
        ++polls;
        assert(polls <= preemptAt + 1 && polls <= 500000);
        if (mode == Cqe::Missing || (mode != Cqe::Ready && now < resumeAt)) return;
        auto *entry = cq + slot * 4;
        const unsigned phase = ((index >> 4) & 1u) ^ unsigned(mode != Cqe::WrongPhase);
        entry[2] = (mode == Cqe::WrongSq ? 1u : 2u) << 16;
        entry[3] = ((index + 1 + unsigned(mode == Cqe::WrongCid)) & 65535u) |
                   (phase << 16) | (unsigned(mode == Cqe::Error) << 17);
    }
    void doorbell(unsigned reg, unsigned value) {
        const unsigned index = journal.submitted, slot = index & 15u;
        assert(value == ((slot + 1) & 15u));
        if (reg == 0x1010) {
            assert(submits++ == acks);
            polls = 0;
            const auto *cmd = sq + slot * 16;
            assert(cmd[0] == (((index + 1) << 16) | 1u) && cmd[12] == ((1u << 30) | 7));
            assert(cmd[10] == journal.file + 8 * (1 + (journal.seq - 1) % Log::records));
            // Even a stale entry with the expected CID and SQID must not be acknowledged.
            cq[4 * slot + 2] = 2u << 16;
            cq[4 * slot + 3] = ((index + 1) & 65535u) | (((index >> 4) & 1u) << 16);
        } else {
            assert(reg == 0x1014 && ++acks == submits);
        }
    }
};

static bool sample(Cqe mode, unsigned gap, unsigned limit) {
    Logger io{mode, gap, limit};
    memcpy(io.out.text, "idle", 4);
    const bool ok = io.journal.commit(io, Log::Hud, 4);
    assert(io.submits == 1 && io.acks == unsigned(ok));
    assert(io.journal.seq == 1 + unsigned(ok) && io.journal.submitted == unsigned(ok));
    if (ok) {
        assert(Log::valid(io.out, 0) && io.journal.boot == 1);
        assert(io.polls == (mode == Cqe::Ready ? 1u : 2u));
    } else {
        assert(!io.journal.boot && !io.journal.commit(io, Log::Hud, 4) && io.submits == 1);
    }
    return ok;
}

static bool resumeConsole() {
    // The last two polls straddle the session deadline. The first page also
    // wraps the command ID, queue slot, CQ phase and log file record index.
    Logger io{Cqe::Delayed, 200, 200};
    io.now = 193;
    io.preemptAt = 499999;
    auto &j = io.journal;
    j.submitted = 65535;
    j.seq = 65 * Log::records;
    j.boot = j.seq - j.submitted;
    Log::Stream stream{};
    constexpr unsigned page = sizeof(io.out.text);
    for (unsigned i = 0; i < page + 7; ++i) stream.put(char('A' + i % 26));
    if (!j.drain(io, stream)) {
        assert(!j.boot && !stream.saved && !io.acks && io.submits == 1);
        return false;
    }
    assert(io.polls == 500000 && io.acks == 1 && io.submits == 1 && j.submitted == 65536);
    assert(stream.saved == page && io.out.offset == 0 && io.out.length == page);
    assert(Log::valid(io.out, Log::records - 1) && !memcmp(io.out.text, stream.memory, page));
    assert(j.drain(io, stream) && io.submits == 1 && stream.saved == page);
    io.mode = Cqe::Ready;
    io.now = 2200;
    io.limit = 2400;
    assert(j.drain(io, stream) && stream.saved == stream.end);
    assert(io.acks == 2 && io.submits == 2 && io.polls == 1 && j.submitted == 65537);
    assert(Log::valid(io.out, 0) && io.out.offset == page && io.out.length == 7);
    assert(!memcmp(io.out.text, stream.memory + page, 7));
    return true;
}

static GaokunNvme::Report report;
bool GaokunNvme::sharedMutable(uint64_t base, uint64_t lba, uint64_t count) {
    return lba >= base && lba + count <= base + 2048;
}
const GaokunNvme::Report &GaokunNvmeBlock::reportSnapshot() const { return report; }
IOReturn GaokunNvmeBlock::openSmartUserClient(GaokunNvmeBlock *, task_t, void *, UInt32,
                                               OSDictionary *, IOUserClient **) {
    return kIOReturnUnsupported;
}

constexpr unsigned burst = 65;
struct Bus {
    uint32_t pages[13 * 1024]{};
    unsigned submitted = 0, acked = 0, spins = 0;
    bool failEarly = false;
    std::promise<void> blocked, resume;
    void spin() { ++spins; }
    void pause() { assert(false); }
    static unsigned sleepUs(Bus &b, unsigned us) {
        assert(us == 125 && b.submitted == 1);
        b.blocked.set_value();
        assert(b.resume.get_future().wait_for(5s) == std::future_status::ready);
        return 1000;
    }
    void sync(uint32_t *p, unsigned bytes) {
        const unsigned index = report.ioSeq;
        if (p != pages + 4096 + (index & 12u) * 4) return;
        assert(bytes == 64 && submitted == acked + 1);
        if (!acked && !resumed) return;
        auto *cq = pages + 4096 + (index & 15u) * 4;
        cq[2] = 1u << 16;
        const bool error = acked == (failEarly ? 1u : burst * 2 + 2);
        cq[3] = ((index + 1) & 65535u) | ((1u ^ ((index >> 4) & 1u)) << 16) | (unsigned(error) << 17);
    }
    bool resumed = false;
    void write(unsigned reg, unsigned val) {
        const unsigned index = report.ioSeq;
        assert(val == ((index + 1) & 15u));
        if (reg == 0x100c) {
            assert(++acked == submitted);
            return;
        }
        assert(reg == 0x1008 && submitted == acked);
        auto *sq = pages + 3072 + (index & 15u) * 16;
        const bool flush = submitted == burst * 2 || submitted == burst * 2 + 1;
        assert(sq[0] == (((index + 1) << 16) | unsigned(!flush)));
        if (!flush) {
            assert(sq[10] == report.writeStart + (submitted % 2) * 16);
            assert(sq[12] == (submitted % 2 ? 0u : 15u));
        }
        pages[4096 + (index & 15u) * 4 + 3] = ((index >> 4) & 1u) << 16;
        ++submitted;
    }
};
struct Queue : GaokunNvme::Queue<Bus> {
    const char *readImage(uint64_t, uint64_t, const uint8_t **, unsigned &) {
        assert(false);
        return "unexpected-read";
    }
};

// Keep SMART in flight until the first full write completes. Freeze its
// timer to verify that only enqueue, never a timer tick, wakes the worker.
struct Smart {
    GaokunNvmeSmart::PollState state{};
    unsigned sleeps = 0;
    bool inFlight() const { return state.inFlight(); }
    bool dueNow() const { return state.due(1); }
    void submit(Queue &q) {
        assert(dueNow() && q.r.writes == 0);
        state.pending.active = true;
    }
    void reap(Queue &q) {
        assert(inFlight() && q.r.writes == 2);
        state.noteResult(GaokunNvmeSmart::ReadStatus::Ok, 1);
    }
    void sleep(IOLock *l, void *ev) {
        assert(state.sleepMs(1) == (++sleeps == 1 ? 1u : 10000u));
        IOLockSleep(l, ev, THREAD_UNINT);
    }
};

struct Completion {
    unsigned calls = 0;
    IOReturn status = 0;
    uint64_t bytes = 0;
    static void done(void *target, void *, IOReturn status, uint64_t bytes) {
        auto &c = *static_cast<Completion *>(target);
        assert(++c.calls == 1);
        c.status = status;
        c.bytes = bytes;
    }
};

static bool run(bool failEarly) {
    report = {};
    report.writeEnable = report.rwRequested = report.fast = true;
    report.headerOk = report.arrayOk = report.protective = true;
    report.rwMatches = report.writeSlot = report.nsid = 1;
    report.sector = 512;
    report.writeStart = 2048;
    report.writeBlocks = GaokunNvme::kSharedImageSectors;
    report.blocks = report.writeStart + report.writeBlocks;
    report.ioSeq = 65534;
    for (unsigned i = 0; i < 13; ++i) report.dma[i] = 0x90000000ULL + 8192 * i;
    Bus bus;
    bus.failEarly = failEarly;
    Queue q{{bus, report, bus.pages, Bus::sleepUs}};
    GaokunNvmeBlock dev;
    Smart smart;
    smart.state.enabled = true;
    uint32_t requests = 0;
    uint64_t reads = 0, writes = 0;
    std::promise<void> configured;
    std::thread worker([&] {
        assert(dev.configure(report, true));
        configured.set_value();
        const auto *error = dev.serve(q, requests, reads, writes, &smart);
        assert(error && !strcmp(error, "write-error"));
    });
    configured.get_future().get();
    dev.lock->await(1);
    IOMemoryDescriptor desc{17 * 512, kIODirectionOut};
    Completion results[burst + 1]{};
    auto enqueue = [&](unsigned i) {
        IOStorageCompletion done{&results[i], Completion::done, nullptr};
        return dev.doAsyncReadWrite(&desc, report.writeStart, 17, nullptr, &done);
    };
    assert(enqueue(0) == kIOReturnSuccess);
    bus.blocked.get_future().get();
    for (unsigned i = 1; i < burst; ++i) assert(enqueue(i) == kIOReturnSuccess);
    auto flush = [&] { return dev.doSynchronizeCache(); };
    auto a = std::async(std::launch::async, flush);
    auto b = std::async(std::launch::async, flush);
    dev.lock->await(2);
    const bool logged = sample(Cqe::Delayed, failEarly ? 7 : 50, failEarly ? 7 : 200);
    bus.resumed = true;
    bus.resume.set_value();
    const auto expected = failEarly ? kIOReturnIOError : kIOReturnSuccess;
    assert(a.get() == expected && b.get() == expected);
    if (!failEarly) {
        dev.lock->await(1);
        assert(enqueue(burst) == kIOReturnSuccess); // Terminate via a real failed CQE.
    }
    worker.join();
    assert(requests == burst + unsigned(!failEarly) && reads == 0);
    for (unsigned i = 0; i < requests; ++i) {
        const bool success = !failEarly && i < burst;
        assert(results[i].calls == 1 && results[i].status == (success ? kIOReturnSuccess : kIOReturnIOError));
        assert(results[i].bytes == (success ? 17 * 512u : failEarly && !i ? 8192u : 0u));
    }
    assert(writes == (failEarly ? 8192u : burst * 17 * 512u));
    assert(bus.acked == bus.submitted && bus.acked == (failEarly ? 2u : burst * 2 + 3));
    assert(bus.spins == 32 && report.flushes == (failEarly ? 0u : 2u));
    assert(dev.lock->wakes == (failEarly ? 3u : 4u));
    assert(smart.sleeps == (failEarly ? 1u : 2u));
    assert(enqueue(0) == kIOReturnNotReady && dev.doSynchronizeCache() == kIOReturnNotReady);
    dev.free();
    return logged;
}

int main() {
    assert(sample(Cqe::Ready, 0, 200) && sample(Cqe::Delayed, 49, 200));
    for (auto mode : {Cqe::Missing, Cqe::WrongCid, Cqe::WrongSq, Cqe::Error, Cqe::WrongPhase}) {
        assert(!sample(mode, 50, 200));
        assert(!sample(mode, 7, 7));
    }
    Logger capped{Cqe::Delayed, 50, 200};
    capped.preemptAt = 500000; // A request for a 500001st poll must be refused.
    assert(!capped.journal.commit(capped, Log::Panic, 0));
    assert(capped.polls == 500000 && !capped.acks && !capped.journal.boot);
    const bool resumed = resumeConsole();
    const bool command = run(false), session = run(true);
    printf("SQ1 writes + barriers + error drain PASS. SQ2 cap PASS. "
           "ACK at command limit=%d session limit=%d console resume=%d\n", command, session, resumed);
    return command && session && resumed ? 0 : 1;
}
