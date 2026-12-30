// SPDX-License-Identifier: BSD-2-Clause-Patent
// See gaokun_cache_slice_host.py. Execute both real methods. Replace only the
// hardware operation, the pool scheduler and the IOKit storage declaration.
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <tuple>
#include <vector>
#include "GaokunVmFastpath.h"
#include "GaokunParallel.h"
#include "types.inc"

using IOReturn = int;
constexpr int kIOReturnSuccess = 0;
constexpr size_t page = 4096, chunk = gkParallelImportChunkBytes;
using Call = std::tuple<uint64_t, size_t, NativeAdrenoCacheOperation>;
static std::vector<Call> calls;
static size_t failAt, tested;
static unsigned offered, dispatched;
static bool busy;

static IOReturn NativeAdrenoMaintainPhysicalPages(uint64_t physical, size_t bytes,
                                                  NativeAdrenoCacheOperation op) {
    assert(bytes);
    calls.emplace_back(physical, bytes, op);
    return calls.size() == failAt ? -71 : 0;
}

extern "C" bool gaokun_parallel_import_range(unsigned long long offset, unsigned long long bytes) {
    return gaokunImportRange(gkLiveMask | gkImportMask, offset, bytes, true);
}

extern "C" bool gaokun_parallel_run(unsigned phase, unsigned count, GaokunSlice fn, void *arg) {
    assert(phase == GkImport && count > 1 && !offered);
    offered = count;
    if (busy) return false;
    // Last slice first. A shared/carry-over search cursor would be incorrect.
    for (unsigned i = count; i; --i) {
        ++dispatched;
        fn(arg, i - 1);
    }
    return true;
}

struct Counted {
    const NativeAdrenoPhysicalSpan *data;
    mutable size_t visits = 0;
    const NativeAdrenoPhysicalSpan &operator[](size_t i) const {
        ++visits;
        return data[i];
    }
};

struct NativeAdrenoMemory {
    Counted spans_;
    size_t span_count_, bytes_;
    bool imported_;
    IOReturn linear(size_t, size_t, NativeAdrenoCacheOperation);
    IOReturn maintainImported(size_t, size_t, NativeAdrenoCacheOperation);
};
#include "cache.inc"

using Spans = std::vector<NativeAdrenoPhysicalSpan>;
static Spans layout(size_t pages, size_t stride) {
    Spans spans(pages);
    size_t count = 0;
    for (size_t i = 0; i < pages;) {
        const size_t length = std::min(stride, pages - i);
        // Deliberately unordered and repeated physical addresses.
        const uint64_t physical = (1 + ((i / stride) * 17) % 103) * 0x1000000ull;
        const bool added = gkvm::appendSpan(spans.data(), count, pages, i * page, physical,
                                           length * page);
        assert(added);
        i += length;
    }
    spans.resize(count);
    return spans;
}

static void check(const Spans &spans, size_t offset, size_t bytes, bool imported,
                  bool unavailable, NativeAdrenoCacheOperation op, size_t fail = 0) {
    const auto &last = spans.back();
    const size_t total = last.offset + last.bytes;
    assert(offset <= total && bytes <= total - offset);
    NativeAdrenoMemory mem{{spans.data()}, spans.size(), total, imported};
    calls.clear();
    offered = dispatched = 0;
    failAt = fail;
    busy = unavailable;
    const auto actual = mem.maintainImported(offset, bytes, op);
    const size_t visits = mem.spans_.visits;
    const auto result = calls;
    const unsigned slices = imported && gaokun_parallel_import_range(offset, bytes)
                            ? unsigned((bytes + chunk - 1) / chunk) : 0;
    assert(offered == slices && dispatched == (busy ? 0 : slices));
    calls.clear();
    mem.spans_.visits = 0;
    int want = 0;
    if (slices && !busy) {
        for (unsigned i = slices; i; --i) {
            const size_t at = (i - 1) * chunk;
            int status = mem.linear(offset + at, std::min(chunk, bytes - at), op);
            if (status) want = status;
        }
    } else {
        want = mem.linear(offset, bytes, op);
    }
    assert(result == calls && actual == want);
    if (fail) assert(actual == -71);
    // Bound all span reads, including binary search and the final sentinel.
    const size_t ranges = dispatched ? dispatched : 1;
    assert(visits <= calls.size() + ranges * 19);
    if (spans.size() == 65536 && dispatched == 512) {
        assert(calls.size() == 65536 && mem.spans_.visits == 65536u * 512);
        std::printf("pages=%zu slices=%u span_reads=%zu->%zu\n",
                    calls.size(), dispatched, mem.spans_.visits, visits);
    }
    ++tested;
}

int main() {
    check(layout(65536, 1), 0, 65536 * page, true, false, NativeAdrenoCleanInvalidate);
    for (size_t stride : {1, 3, 127, 128, 131, 563, 2048}) {
        const auto spans = layout(2048, stride);
        for (auto op : {NativeAdrenoClean, NativeAdrenoCleanInvalidate, NativeAdrenoInvalidate}) {
            for (size_t first : {0, 1, 127, 128, 129, 511, 1023}) {
                for (size_t length : {1, 511, 512, 513, 1024}) {
                    for (bool occupied : {false, true})
                        check(spans, first * page, length * page, true, occupied, op);
                }
            }
            check(spans, 2047 * page, page, true, false, op);
            check(spans, 2048 * page, 0, true, false, op);
            check(spans, page - 1, 4 * chunk + 2, true, false, op);
            check(spans, 0, 8 * chunk, false, false, op);
            check(spans, 0, 8 * chunk, true, true, op, 1);
            check(spans, page, 4 * chunk + page, true, false, op, 1);
            check(spans, page, 4 * chunk + page, true, false, op, 4);
        }
    }
    std::printf("cache range equivalence: %zu cases\n", tested);
}
