// SPDX-License-Identifier: BSD-2-Clause-Patent
// gaokun_parallel_frame_host.py supplies the real pool, cache and frame code.
// Synchronize on work completed, never on an elapsed-time threshold.
#include "GaokunParallel.h"
#include "GaokunVmFastpath.h"
#include "host.inc"
#include "types.inc"

using IOReturn = int;
using vm_offset_t = uintptr_t;
using ppnum_t = uint32_t;
constexpr int kIOReturnSuccess = 0, kIOReturnBadArgument = -1, kIOReturnUnsupported = -2;
constexpr size_t block = 4096, bytes = gkParallelImportMaxBytes, pages = bytes / block;
constexpr size_t slicePages = gkParallelImportChunkBytes / block, faultStride = 64;
constexpr uint64_t base = 1ull << 32;
static_assert(gaokunImportSliceCount(bytes) == 512 && pages == 65536 && slicePages == 2 * faultStride);
static unsigned stride, parked;
static std::promise<void> halfway;
static bool resume, inject;
static std::atomic<size_t> failedPage{pages};
static std::atomic<unsigned> hits[3][pages]{}, windows[3]{}, completed[3]{};
static thread_local unsigned barriers, lines;
static thread_local bool pinned;
static thread_local uintptr_t aliasBase;
static thread_local NativeAdrenoCacheOperation kind;

static uint64_t mach_absolute_time() { return 0; }
static bool pmap_valid_page(ppnum_t) { return true; }
static vm_offset_t phystokv(uint64_t pa) {
    CHECK(pinned && barriers == 1 && pa >= base && !(pa % block));
    aliasBase = pa;
    // The last helper owns this slice before any helper can retire. Fail its
    // last page after 63 valid pages in the second physical run of the slice.
    if (inject && helperId == limit && failedPage == pages) {
        const size_t raw = (pa - base) / block;
        const size_t logical = raw - raw / (stride + 1);
        if (logical % slicePages == slicePages - 1) {
            CHECK(logical >= pages / 2 && logical < pages / 2 + limit * slicePages);
            CHECK(lines == (faultStride - 1) * 64);
            failedPage = logical;
            return 0;
        }
    }
    return pa;
}
static void disable_preemption() {
    CHECK(!pinned);
    pinned = true;
    barriers = lines = 0;
}
static void runBarrier() {
    CHECK(pinned && barriers < 2);
    CHECK(barriers ? lines && lines <= 64 * 64 && !(lines % 64) : !lines);
    ++barriers;
}
static void enable_preemption() {
    CHECK(pinned && barriers == 2);
    pinned = false;
    ++windows[kind];
}
static void hostLine(uintptr_t address, NativeAdrenoCacheOperation op) {
    CHECK(pinned && barriers == 1 && address >= base && address % block == (lines % 64) * 64);
    CHECK(address == aliasBase + (lines % 64) * 64);
    if (!lines) kind = op;
    CHECK(kind == op);
    if (!(lines++ % 64)) {
        const size_t raw = (address - base) / block;
        CHECK(raw % (stride + 1) < stride); // No access to a physical guard hole.
        const size_t logical = raw - raw / (stride + 1);
        CHECK(logical < pages && hits[op][logical]++ == 0);
    }
}
static void noteMaintenance(uint64_t, size_t length) {
    CHECK(!pinned && length && !(length % block));
    const auto count = (completed[kind] += unsigned(length / block));
    if (kind != NativeAdrenoCleanInvalidate) return;
    const bool first = !pendingBarrier[helperId].exchange(true);
    if (helperId ? !first : count != pages / 2) return;
    Lock lk(mutex);
    if (helperId) ++parked;
    else halfway.set_value();
    changed.notify_all();
    changed.wait(lk, [] { return resume; });
}
#include "physical.inc"

struct NativeAdrenoMemory {
    const NativeAdrenoPhysicalSpan *spans_;
    size_t span_count_, bytes_;
    bool imported_;
    IOReturn maintainImported(size_t, size_t, NativeAdrenoCacheOperation);
};
#include "cache.inc"

// Count the actual frame callbacks and cover every 16 KiB page, including
// both short final bands. No display mapping or GPU output is accessed.
constexpr unsigned page = 16384, outputBytes = 2560 * 1600 * 4 + page;
namespace screen { constexpr uint32_t sentinel = 0x5a5a5a5a; }
struct Coverage {
    std::atomic<unsigned> visits[gkFrameBytes / page]{}, calls{0};
    void touch(uint64_t at, size_t size, size_t total) {
        CHECK(size && !(at % page) && !(size % page) && at < total && size <= total - at);
        for (size_t i = at / page; i < (at + size) / page; ++i) CHECK(visits[i]++ == 0);
        ++calls;
    }
    void verify(size_t total, unsigned expected) {
        CHECK(calls.exchange(0) == expected);
        for (size_t i = 0; i < total / page; ++i) CHECK(visits[i].exchange(0) == 1);
    }
};
static Coverage source;
constexpr uint64_t srcBase = 0x200000, srcSize = gkFrameBytes;
static bool landscapeGop(int) { return true; }
static void flush_dcache64(uint64_t addr, unsigned size, bool physical) {
    CHECK(!physical && addr >= srcBase);
    source.touch(addr - srcBase, size, srcSize);
}
struct Presenter {
    Coverage dest;
    uint32_t marker[page / 4]{}, seq = 9;
    bool armed = false, coherent = false, scanTarget = false, pack565 = false;
    Presenter &output() { return *this; }
    void *mapping() { return marker; }
    int acquireDeviceWrites(size_t at, size_t size) {
        dest.touch(at, size, outputBytes);
        return 0;
    }
#include "acquire.inc"
};
static void frame(bool busy) {
    const unsigned prior = get(overlap);
    constexpr int video = 1;
#include "flush.inc"
    maintainSource();
    maintainSource(); // A second request for the same swap must be a no-op.
    source.verify(srcSize, busy ? 1 : 63);
    CHECK(get(overlap) == prior + unsigned(busy));
    // Rotation is submitted to the GPU. This negative probe is not a CPU rotate job.
    auto forbidden = [](unsigned) { CHECK(false); };
    CHECK(!gaokunParallel(GkRotate, 63, forbidden) && get(overlap) == prior + unsigned(busy));
    Presenter presenter;
    for (auto &word : presenter.marker) word = screen::sentinel;
    presenter.marker[0] = presenter.seq;
    CHECK(presenter.acquire(true) == presenter.marker + page / 4);
    presenter.dest.verify(outputBytes, busy ? 1 : 32);
    CHECK(get(overlap) == prior + 2 * unsigned(busy));
}

static void checkPages(NativeAdrenoCacheOperation op, unsigned trim) {
    const bool failed = inject && op == NativeAdrenoCleanInvalidate;
    const size_t missing = failed ? failedPage.load() : pages;
    if (failed) CHECK(missing < pages && missing % slicePages == slicePages - 1);
    // noteMaintenance accounts only complete physical calls. The 63 pages
    // before the failed lookup must still have received each line exactly once.
    CHECK(completed[op] == pages - 2 * trim - (failed ? faultStride : 0));
    for (unsigned i = 0; i < pages; ++i)
        CHECK(hits[op][i] == unsigned(i >= trim && i < pages - trim && i != missing));
}
static void contend(NativeAdrenoMemory &memory, NativeAdrenoCacheOperation op, unsigned trim) {
    const unsigned prior = get(overlap);
    frame(true);
    // Distinguish operations on the same logical pages. A rejected enqueue
    // must execute no slice before maintainImported falls back to one walk.
    CHECK(memory.maintainImported(trim * block, bytes - 2 * trim * block, op) == 0);
    CHECK(get(overlap) == prior + 3 && !get(calls[GkImport]));
    checkPages(op, trim);
}

int main(int argc, char **argv) {
    CHECK(argc == 3);
    limit = unsigned(std::atoi(argv[1]));
    stride = unsigned(std::atoi(argv[2]));
    inject = stride == faultStride;
    CHECK(limit && limit <= 3 && (stride == 1 || stride == 259 || inject));
    std::vector<NativeAdrenoPhysicalSpan> spans(pages);
    size_t n = 0;
    for (size_t i = 0; i < pages; ++i)
        CHECK(gkvm::appendSpan(spans.data(), n, pages, i * block, base + (i + i / stride) * block, block));
    CHECK(n == (pages + stride - 1) / stride);
    NativeAdrenoMemory memory{spans.data(), n, bytes, true};
    gaokun_parallel_start();
    CHECK(workers == limit && gaokun_parallel_frame_imports(true));
    frame(false);
    std::atomic<bool> returned{false};
    std::thread caller([&] {
        const auto status = memory.maintainImported(0, bytes, NativeAdrenoCleanInvalidate);
        const auto expected = inject ? kIOReturnUnsupported : kIOReturnSuccess;
        CHECK(status == expected);
        returned = true;
    });
    // Do not race the production try-lock by observing the pool too early.
    halfway.get_future().wait();
    Lock lk(mutex);
    CHECK(pool.busy && pool.job && pool.job->count == 512 && !pool.active);
    CHECK(completed[NativeAdrenoCleanInvalidate] == pages / 2 && get(pool.job->next) == 256);
    const auto epoch = pool.epoch;
    lk.unlock();
    contend(memory, NativeAdrenoClean, 0);
    lk.lock();
    CHECK(pool.epoch == epoch && pool.busy && pool.job && !returned);
    holdLastBarrier = true;
    launch.set_value();
    changed.wait(lk, [] { return parked == limit; });
    CHECK(pool.active == limit && get(pool.job->next) == 256 + limit);
    lk.unlock();
    frame(true);
    lk.lock();
    CHECK(pool.busy && pool.job && pool.epoch == epoch && pool.active == limit && !returned);
    resume = true;
    changed.notify_all();
    changed.wait(lk, [] { return lastAtBarrier && joinSleeps && pool.active == 1; });
    CHECK(!pool.job && pool.busy && !returned && pendingBarrier[limit]);
    lk.unlock();
    checkPages(NativeAdrenoCleanInvalidate, 0);
    contend(memory, NativeAdrenoInvalidate, 1);
    lk.lock();
    CHECK(pool.epoch == epoch && pool.busy && !pool.job && !returned && pendingBarrier[limit]);
    holdLastBarrier = false;
    changed.notify_all();
    lk.unlock();
    caller.join();
    CHECK(returned && helperBarriers == limit && get(helped[GkImport]) == 1);
    for (auto &pending : pendingBarrier) CHECK(!pending);
    checkPages(NativeAdrenoCleanInvalidate, 0);
    checkPages(NativeAdrenoClean, 0);
    checkPages(NativeAdrenoInvalidate, 1);
    // Each span/slice intersection starts a fresh group of at most 64 pages.
    // Splitting 259-page spans adds eight groups without repeating any page.
    if (inject) {
        for (auto &w : windows) CHECK(w == pages / faultStride);
    } else {
        CHECK(windows[NativeAdrenoCleanInvalidate] == (stride == 1 ? 65536u : 1274u));
        CHECK(windows[NativeAdrenoClean] == (stride == 1 ? 65536u : 1266u));
        CHECK(windows[NativeAdrenoInvalidate] == (stride == 1 ? 65534u : 1266u));
    }
    lk.lock();
    CHECK(!pool.busy && !pool.job && !pool.active);
    CHECK(get(overlap) == 8 && get(calls[GkImport]) == 1 && !get(calls[GkRotate]));
    // With the pool idle but the lock held by this observer, the display
    // thread must complete both full-range fallbacks without waiting for us.
    const auto closedEpoch = pool.epoch;
    std::thread collision([] { frame(true); });
    collision.join();
    CHECK(get(overlap) == 10 && pool.epoch == closedEpoch && !pool.busy);
    stopping = true;
    jobs.notify_all();
    lk.unlock();
    for (auto &t : threads) t.join();
    // Repeat caller-only admission without idle-worker try-lock races.
    frame(false);
    CHECK(get(overlap) == 10 && get(calls[GkImport]) == 1 && !get(calls[GkRotate]));
    CHECK(get(calls[GkFlush]) == 2 && get(calls[GkAcquire]) == 2);
    std::printf("PASS workers=%u spans=%zu slices=512 busy=8 locked=2 fault=%u windows=%u/%u/%u\n",
                limit, n, unsigned(inject),
                windows[NativeAdrenoCleanInvalidate].load(), windows[NativeAdrenoClean].load(),
                windows[NativeAdrenoInvalidate].load());
}
