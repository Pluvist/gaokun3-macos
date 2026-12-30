// SPDX-License-Identifier: BSD-2-Clause-Patent
// Compiled by usb_store_pressure.py. All transfers end in local byte arrays.
#include <cassert>
#include <initializer_list>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#define GK3_SHARED_APFS 1
#include "GaokunNvme.h"
#include "GaokunUsbExfat.h"


// Use the ordinary data-read plan only. Image verification is outside this fixture.
namespace GkImages {
template<class Q> const char *read(Q &q, uint64_t lba, uint64_t count, const uint8_t **p, unsigned &n) {
    n = count > 64 ? 64 : unsigned(count);
    *p = reinterpret_cast<const uint8_t *>(q.pages + (n > 8 ? 5120 : 2048));
    return n > 8 ? q.batchRead(lba, n) : q.read(lba, n);
}
}
bool GaokunNvme::sharedMutable(uint64_t, uint64_t, uint64_t) { return false; }

namespace {
struct Controller;
struct Device;
void mmioWr64(uintptr_t, uint64_t);
bool ringEndpoint(Controller *, const Device *, unsigned);
void recoverBulkEp(Controller *, Device *, uint32_t);
void dmaCleanRange(const void *, size_t) {}
void dmaInvalRange(const void *, size_t) {}
void dmaBarrier() {}
uint64_t clockUs;
uint64_t nowUs() { return clockUs; }
void delayUs(uint64_t n) { clockUs += n; }
void bzero(void *p, size_t n) { memset(p, 0, n); }
bool locked;
constexpr int THREAD_UNINT = 1, THREAD_WAITING = 2, THREAD_CONTINUE_NULL = 0;
constexpr unsigned kMicrosecondScale = 1000;
using event_t = void *;
// Existing deadline cases count only device work. The fairness cases below
// additionally advance wall time by the requested wait and any wakeup lag.
namespace pace {
bool enabled, reject;
uint64_t resumed, maxBusy, lag;
unsigned pauses;
void sample() {
    if (clockUs - resumed > maxBusy) maxBusy = clockUs - resumed;
}
void pause(unsigned us) {
    assert(!locked);
    if (!enabled) return;
    sample();
    ++pauses;
    clockUs += us + lag;
    resumed = clockUs;
}
}
[[maybe_unused]] int assert_wait_timeout(event_t ev, int mode, unsigned us, unsigned scale) {
    assert(!locked && ev && mode == THREAD_UNINT && us == 50 && scale == kMicrosecondScale);
    return pace::reject ? 0 : THREAD_WAITING;
}
[[maybe_unused]] void thread_block(int cont) { assert(cont == THREAD_CONTINUE_NULL); pace::pause(50); }
[[maybe_unused]] void IOSleep(unsigned ms) { assert(ms == 1); pace::pause(1000); }
#include "store.inc"

enum class Fault { None, ZlpStall, ShortCbw, ShortData, Excess, ShortCsw, Residue, Tag,
                   Missing, MissingStatus, DataBurst, DataStall, FailedRecovery, Empty };
alignas(64) uint8_t arena[kUsbArenaBytes];
uint32_t pages[kUsbQueuePages * 1024];
Engine m;
GaokunNvme::Report report;
Queue q{m, report, pages};
struct Script {
    Fault fault;
    uint32_t cbws, data, csws, stalls, noise, consumed, cost, dataNoise;
    uint64_t trb;
    uint32_t status, control;
    bool sentZlp;
} sim;

void reset(Fault fault = Fault::None) {
    clockUs = 0;
    sim = {};
    sim.fault = fault;
    sim.cost = 1;
    m = {};
    auto &x = m.xhci;
    x.dma = arena;
    x.dmaSize = sizeof(arena);
    x.dmaBusBase = 0x100001000ULL;
    x.event = xhciAlloc(&x, kEventRingTrbs * kTrbSize, 64);
    x.eventCycle = 1;
    m.dev.slot = 1;
    m.outDci = 2;
    m.inDci = 3;
    for (unsigned dci = 2; dci <= 3; ++dci)
        ringInit(&x, &m.dev.ep[dci], xhciAlloc(&x, kEpRingTrbs * kTrbSize, 64), kEpRingTrbs);
    m.cbwDma = xhciAlloc(&x, 64, 64);
    m.cswDma = xhciAlloc(&x, 64, 64);
    m.dataDma = xhciAlloc(&x, kUsbMaxDataBytes, 65536);
    assert(m.dataDma && !(dmaAddr(&x, m.dataDma) & 65535));
    m.sectorSize = 512;
    m.sectors = 8192;
    m.vgptActive = true;
    m.fileExtentCount = 1;
    m.fileExtents[0] = {256, 2048};
    report = {};
    report.blocks = kVgptDataLba + 2048;
    report.sector = 512;
    report.fast = true;
}

// Refill each newly available slot. Use finite bursts so the unmodified
// implementation also terminates and reports how much work it performed.
void produce() {
    auto &x = m.xhci;
    auto *slot = x.event + x.eventIndex * kTrbSize;
    if (sim.noise) {
        writeTrb(slot, sim.noise--, kXhciCompSuccess << 24, (34U << 10) | x.eventCycle);
    } else if (sim.trb) {
        writeTrb(slot, sim.trb, sim.status, sim.control | x.eventCycle);
        sim.trb = 0;
    }
}
void mmioWr64(uintptr_t reg, uint64_t val) {
    auto &x = m.xhci;
    assert(reg == x.ir0 + kXhciIrErdp);
    assert(val == (dmaAddr(&x, x.event + x.eventIndex * kTrbSize) | 8U));
    ++sim.consumed;
    clockUs += sim.cost;
    produce();
}
void recoverBulkEp(Controller *x, Device *, uint32_t dci) {
    assert(dci == m.inDci);
    ++sim.stalls;
    if (sim.fault == Fault::FailedRecovery) x->failed = true;
}
bool ringEndpoint(Controller *x, const Device *d, unsigned dci) {
    const auto &r = d->ep[dci];
    const auto *slot = r.base + (r.index ? r.index - 1 : r.count - 2) * kTrbSize;
    const auto bytes = rdLe32(slot + 8);
    sim.trb = dmaAddr(x, slot);
    sim.control = (d->slot << 24) | (dci << 16) | (kTrbTransferEvent << 10);
    sim.status = kXhciCompSuccess << 24;
    const auto shortBy = [](uint32_t n) { sim.status = (kXhciCompShortPacket << 24) | n; };
    if (rdLe64(slot) == dmaAddr(x, m.cbwDma)) {
        assert(dci == m.outDci && bytes == 31 && rdLe32(m.cbwDma) == 0x43425355U);
        ++sim.cbws;
        if (sim.fault == Fault::ShortCbw) shortBy(1);
    } else if (rdLe64(slot) == dmaAddr(x, m.dataDma)) {
        assert(bytes == rdLe32(m.cbwDma + 8) && bytes <= kUsbMaxDataBytes);
        assert(dci == (m.cbwDma[12] ? m.inDci : m.outDci));
        ++sim.data;
        if (dci == m.inDci) memset(m.dataDma, 0x5a, bytes);
        if (sim.fault == Fault::ShortData) shortBy(1);
        if (sim.fault == Fault::Excess) shortBy(bytes + 1);
        if (sim.fault == Fault::DataStall || sim.fault == Fault::FailedRecovery)
            sim.status = kXhciCompStall << 24;
        if (sim.fault == Fault::DataBurst) sim.noise = sim.dataNoise;
        if (sim.fault == Fault::Empty) sim.trb = 0;
        if (sim.fault == Fault::Missing) {
            sim.trb = 0;
            sim.cost = 100;
            sim.noise = 65536;
        }
    } else {
        assert(rdLe64(slot) == dmaAddr(x, m.cswDma) && dci == m.inDci && bytes == 13);
        ++sim.csws;
        if (sim.fault == Fault::ZlpStall && sim.csws == 1) shortBy(13);
        if (sim.fault == Fault::ZlpStall && sim.csws == 2) sim.status = kXhciCompStall << 24;
        if (sim.fault == Fault::ShortCsw) shortBy(1);
        if (sim.fault == Fault::MissingStatus) {
            if (!sim.sentZlp) {
                sim.sentZlp = true;
                shortBy(13);
            } else {
                sim.trb = 0;
                sim.cost = 137;
                sim.noise = 20000;
            }
        }
        wrLe32(m.cswDma, 0x53425355U);
        wrLe32(m.cswDma + 4, rdLe32(m.cbwDma + 4) + (sim.fault == Fault::Tag));
        wrLe32(m.cswDma + 8, sim.fault == Fault::Residue);
        m.cswDma[12] = 0;
    }
    produce();
    return true;
}

void transfers() {
    reset();
    assert(q.batchRead(kVgptDataLba, 0) && q.batchRead(kVgptDataLba, 65));
    assert(q.batchRead(report.blocks - 63, 64) && q.read(kVgptDataLba, 9) && sim.cbws == 0);
    for (unsigned i = 0; i < 2048; ++i) {
        assert(!q.batchRead(kVgptDataLba + (i % 32) * 64, 64));
        assert(pages[5120] == 0x5a5a5a5a && pages[kUsbQueuePages * 1024 - 1] == 0x5a5a5a5a);
    }
    assert(report.reads == 2048 && sim.cbws == 2048 && sim.data == 2048 && sim.csws == 2048);
    assert(mscTransferNative(&m, 0, 128, true) && !mscTransferNative(&m, 0, 129, true));
    assert(sim.cbws == 2049);
    reset(Fault::ZlpStall);
    assert(mscWrite512(&m, 256, 16, pages));
    assert(sim.cbws == 1 && sim.data == 1 && sim.csws == 3 && sim.stalls == 1);
    for (auto f : {Fault::ShortCbw, Fault::ShortData, Fault::Excess, Fault::ShortCsw,
                   Fault::Residue, Fault::Tag}) {
        reset(f);
        assert(q.batchRead(kVgptDataLba, 64));
        assert(!report.ioSeq && !report.reads && !pages[5120] && sim.cbws == 1);
        assert(sim.data == unsigned(f != Fault::ShortCbw));
        assert(sim.csws == unsigned(f != Fault::ShortCbw && f != Fault::Excess));
    }
    reset(Fault::ShortData);
    assert(!mscWrite512(&m, 256, 16, pages));
    assert(sim.cbws == 1 && sim.data == 1 && sim.csws == 1);
    puts("PASS 2048 x 32 KiB, 64 KiB cap, short CBW/data/CSW, residue/tag, ZLP+stall, no write replay");
}

bool dataDeadline() {
    // Completion becomes visible when the last unrelated event is released.
    // The 5 s boundary falls inside a ring. An event posted just before it
    // remains valid even when returning its ERDP credit takes until the limit.
    bool ok = true;
    for (unsigned n : {49999U, 50000U, 50001U}) {
        reset(Fault::DataBurst);
        sim.cost = 100;
        sim.dataNoise = n;
        const bool success = !q.batchRead(kVgptDataLba, 64);
        const bool expected = n < 50000;
        printf("data ready at %u us: success=%d, failed=%d, CSWs=%u, data polls=%u\n",
               n * sim.cost, success, m.xhci.failed, sim.csws, sim.consumed - 1 - sim.csws);
        assert(sim.cbws == 1 && sim.data == 1);
        if (success != expected || m.xhci.failed == expected || sim.csws != unsigned(expected) ||
            report.ioSeq != unsigned(expected) || report.reads != unsigned(expected) ||
            pages[5120] != (expected ? 0x5a5a5a5aU : 0U) || sim.consumed != 50001 + unsigned(expected))
            ok = false;
    }
    return ok;
}

bool stalledRecovery() {
    // A recovered data STALL still needs its status phase. A good CSW
    // alone cannot turn the missing payload into a successful batch read.
    reset(Fault::DataStall);
    assert(q.batchRead(kVgptDataLba, 64) && !m.xhci.failed && !report.ioSeq);
    assert(sim.cbws == 1 && sim.data == 1 && sim.stalls == 1 && sim.csws == 1);

    reset(Fault::FailedRecovery);
    memset(m.cswDma, 0xa5, 16);
    assert(q.batchRead(kVgptDataLba, 64) && m.xhci.failed && !report.ioSeq);
    assert(sim.cbws == 1 && sim.data == 1 && sim.stalls == 1 && !sim.csws);
    bool untouched = true;
    for (unsigned i = 0; i < 16; ++i) untouched &= m.cswDma[i] == 0xa5;
    printf("failed data STALL recovery: CSW buffer unchanged=%d\n", untouched);
    return untouched;
}

// One worker, prefilled FIFO. No kernel threads, blocking, or device I/O.
using IOLock = int;
using IOReturn = int;
using thread_t = int;
constexpr int THREAD_NULL = 0;
constexpr int kIOReturnSuccess = 0, kIOReturnNotWritable = 1, kIOReturnIOError = 2;
unsigned released, freed, completed, woken;
void IOLockLock(IOLock *) { assert(!locked); locked = true; }
void IOLockUnlock(IOLock *) { assert(locked); locked = false; }
void IOLockSleep(IOLock *, void *, int) { assert(false); }
void IOLockWakeup(IOLock *, void *, bool) { assert(locked); ++woken; }
void IOFree(void *, size_t) { ++freed; }
struct IOMemoryDescriptor {
    void release() { ++released; }
    unsigned writeBytes(uint64_t, const void *, unsigned) { assert(false); return 0; }
    unsigned readBytes(uint64_t, void *, unsigned) { assert(false); return 0; }
};
struct IOStorageCompletion {
    void *target, *parameter;
    void (*action)(void *, void *, IOReturn, uint64_t);
};
struct Worker {
#include "worker.inc"
};

#include "usb_store_fairness.inc"

bool backlog() {
    reset(Fault::Missing);
    Worker worker{};
    worker.online = true;
    worker.sector = 512;
    IOMemoryDescriptor buffer;
    Worker::Request queued[65]{};
    for (unsigned i = 0; i < 64; ++i) {
        auto &req = queued[i];
        req.buffer = &buffer;
        req.op = Worker::Op::Read;
        req.block = kVgptDataLba;
        req.count = 64;
        req.completion = {queued, &req, [](void *base, void *p, IOReturn st, uint64_t n) {
            assert(!locked && st == kIOReturnIOError && n == 0);
            assert(static_cast<Worker::Request *>(base) + completed == p);
            ++completed;
        }};
        worker.enqueueNvmeRequest(&req);
    }
    queued[64].op = Worker::Op::Flush;
    worker.enqueueNvmeRequest(&queued[64]);
    uint32_t requests = 0;
    uint64_t read = 0, written = 0;
    const char *failure = worker.serve(q, requests, read, written);
    assert(failure && !strcmp(failure, "usb-batch-read-error") && !worker.online && m.xhci.failed);
    assert(requests == 64 && completed == 64 && freed == 64 && released == 64 && !read && !written);
    assert(woken == 1 && queued[64].finished && !queued[64].success && !worker.head && !worker.tail);
    assert(sim.cbws == 1 && sim.data == 1 && !sim.csws && !report.ioSeq);
    // Even a caller entering again after failure must not touch in-flight DMA.
    static uint8_t saved[sizeof(arena)];
    memcpy(saved, arena, sizeof(arena));
    const auto tag = m.tag;
    assert(q.batchRead(kVgptDataLba, 64) && sim.cbws == 1 && sim.data == 1);
    assert(!mscWrite512(&m, 256, 16, pages) && !mscSync(&m));
    assert(sim.cbws == 1 && sim.data == 1 && !sim.csws);
    const bool untouched = !memcmp(saved, arena, sizeof(arena));
    printf("post-timeout read/write/sync: DMA unchanged=%d, tags advanced=%u\n", untouched, m.tag - tag);
    printf("missing data: %u unrelated events, %llu simulated us; 64 error callbacks, 1 flush wake\n",
           sim.consumed - 1, static_cast<unsigned long long>(clockUs - 1));
    return clockUs - 1 == 5000000 && sim.consumed == 50001 && untouched && m.tag == tag;
}

// Two consecutive service failures with a fresh worker per publication.
// reset() models completed teardown and reinitialization. It does not model
// link detection or prove that a controller stopped DMA on physical detach.
bool disconnectTwice() {
    bool bounded = true;
    reset();
    for (unsigned cycle = 1; cycle <= 2; ++cycle) {
        assert(!m.xhci.failed && !locked && sim.cost == 1);
        sim.fault = cycle == 1 ? Fault::Missing : Fault::MissingStatus;
        const auto cbws = sim.cbws, data = sim.data, csws = sim.csws, seq = report.ioSeq;
        const auto start = clockUs;
        released = freed = completed = woken = 0;
        Worker worker{};
        worker.online = true;
        worker.sector = 512;
        IOMemoryDescriptor buffer;
        Worker::Request list[66]{};
        for (unsigned i = 0; i < 66; ++i) {
            auto &req = list[i];
            if (i == 1 || i == 65) {
                req.op = Worker::Op::Flush;
            } else {
                req.op = Worker::Op::Read;
                req.block = kVgptDataLba;
                req.count = 64;
                req.buffer = &buffer;
                req.completion = {list, &req, [](void *base, void *p, IOReturn st, uint64_t n) {
                    assert(!locked && st == kIOReturnIOError && n == 0);
                    assert(static_cast<Worker::Request *>(base) + completed + (completed != 0) == p);
                    assert(woken == unsigned(completed != 0));
                    ++completed;
                }};
            }
            worker.enqueueNvmeRequest(&req);
        }
        uint32_t requests = 0;
        uint64_t read = 0, written = 0;
        const char *failure = worker.serve(q, requests, read, written);
        assert(failure && !strcmp(failure, "usb-batch-read-error") && m.xhci.failed);
        assert(!worker.online && !worker.head && !worker.tail && !locked);
        assert(requests == 64 && completed == 64 && freed == 64 && released == 64);
        assert(list[1].finished && !list[1].success && list[65].finished && !list[65].success);
        assert(woken == 2 && !read && !written && report.ioSeq == seq);
        assert(sim.cbws == cbws + 1 && sim.data == data + 1 && sim.csws == csws + (cycle == 1 ? 0 : 2));
        for (unsigned i = 5120; i < kUsbQueuePages * 1024; ++i) assert(!pages[i]);
        // CBW costs 1 us. In the second transaction data and a ZLP also
        // cost 1 us each before the missing CSW starts its own deadline.
        const uint64_t elapsed = clockUs - start - (cycle == 1 ? 1 : 3);
        const uint64_t budget = cycle == 1 ? 5000000 : 2000000;
        const bool within = elapsed >= budget && elapsed < budget + sim.cost;
        bounded &= within;
        printf("disconnect %u: phase=%s wait=%llu us total=%llu us quantum=%u bounded=%d errors=%u flushes=%u\n",
               cycle, cycle == 1 ? "data" : "status-after-ZLP",
               static_cast<unsigned long long>(elapsed), static_cast<unsigned long long>(clockUs - start),
               sim.cost, within, completed, woken);

        // A late completion is already in memory and deferred when the old
        // worker exits. The failed controller must not consume it again.
        auto &x = m.xhci;
        const uint64_t pa = dmaAddr(&x, m.dev.ep[m.inDci].base);
        const uint32_t control = (m.dev.slot << 24) | (m.inDci << 16) | (kTrbTransferEvent << 10);
        Event stale{pa, kXhciCompSuccess << 24, control, kTrbTransferEvent, kXhciCompSuccess};
        deferEvent(&x, stale);
        writeTrb(x.event, pa, stale.status, control | 1U);
        const auto pending = x.deferredCount, polls = sim.consumed;
        Event out{};
        assert(pending && !awaitEvent(&x, kTrbTransferEvent, pa, &out, 1));
        assert(x.deferredCount == pending && sim.consumed == polls);
        reset();
        assert(!x.failed && !x.deferredCount && !x.eventIndex && !xhciPoll(&x, &out));
        assert(dmaAddr(&x, m.dev.ep[m.inDci].base) == pa);
        assert(!q.batchRead(kVgptDataLba, 64));
        assert(report.ioSeq == 1 && report.reads == 1 && sim.consumed == 3);
        assert(sim.cbws == 1 && sim.data == 1 && sim.csws == 1 && !x.deferredCount);
        assert(pages[5120] == 0x5a5a5a5a && pages[kUsbQueuePages * 1024 - 1] == 0x5a5a5a5a);
        assert(completed == 64 && woken == 2 && !worker.online && !worker.head && !worker.tail);
        printf("restart %u: same TRB address, stale events cleared, fresh 32 KiB read in %llu us\n",
               cycle, static_cast<unsigned long long>(clockUs));
    }
    return bounded;
}

bool pressure() {
    Event got{};
    auto &x = m.xhci;
    // Real completions still obey the existing oldest-out rule at capacity.
    reset();
    for (unsigned i = 1; i <= kMaxDeferredEvents + 1; ++i)
        deferEvent(&x, {i, 0, 0, kTrbTransferEvent, kXhciCompSuccess});
    assert(!takeDeferred(&x, kTrbTransferEvent, 1, &got));
    assert(!takeDeferred(&x, kTrbCommandCompletion, 2, &got));
    for (unsigned i = 2; i <= kMaxDeferredEvents + 1; ++i) {
        assert(awaitEvent(&x, kTrbTransferEvent, i, &got, 0));
        assert(got.parameter == i && !x.failed && !sim.consumed);
    }
    assert(!x.deferredCount);

    bool ok = true;
    for (auto drain : {probeDrain, connectDrain}) {
        reset();
        deferEvent(&x, {42, 0, 0, kTrbCommandCompletion, kXhciCompSuccess});
        sim.noise = 4096;
        produce();
        drain(&x);
        const bool kept = takeDeferred(&x, kTrbCommandCompletion, 42, &got);
        printf("%s: %u events, saved completion retained=%d\n",
               drain == probeDrain ? "root port" : "connect", sim.consumed, kept);
        if (!kept || sim.consumed != kEventRingTrbs || x.deferredCount) ok = false;
    }

    reset();
    sim.noise = kEventRingTrbs + 1;
    produce();
    assert(!awaitEvent(&x, kTrbTransferEvent, 42, &got, 0) && x.failed);
    ok = ok && sim.consumed == kEventRingTrbs;

    for (unsigned n : {0U, kEventRingTrbs - 1, kEventRingTrbs, kEventRingTrbs * 3}) {
        reset();
        sim.noise = n;
        sim.trb = 42;
        sim.status = kXhciCompSuccess << 24;
        sim.control = kTrbTransferEvent << 10;
        produce();
        assert(awaitEvent(&x, kTrbTransferEvent, 42, &got, 1));
        assert(got.parameter == 42 && !x.failed && clockUs == n + 1);
    }
    reset();
    assert(!awaitEvent(&x, kTrbTransferEvent, 42, &got, 1) && x.failed && clockUs == 1000);

    reset();
    sim.noise = 4096;
    sim.cost = 8;
    sim.trb = 42;
    sim.status = kXhciCompSuccess << 24;
    sim.control = kTrbTransferEvent << 10;
    produce();
    const bool late = awaitEvent(&x, kTrbTransferEvent, 42, &got, 1);
    printf("1 ms wait: %u events, %llu simulated us, accepted late completion=%d\n",
           sim.consumed, static_cast<unsigned long long>(clockUs), late);
    return ok && !late && x.failed && sim.consumed == 125 && clockUs == 1000;
}
} // namespace

int main() {
    transfers();
    const bool bounded = pressure();
    const bool boundary = dataDeadline();
    const bool recovered = stalledRecovery();
    const bool drained = backlog();
    const bool repeated = disconnectTwice();
    const bool fair = fairness::run();
    const bool ok = bounded && boundary && recovered && drained && repeated && fair;
    puts(ok ? "PASS bounded USB event processing" : "FAIL USB event pressure");
    return ok ? 0 : 1;
}
