// SPDX-License-Identifier: BSD-2-Clause-Patent
// Compile via gaokun_physical_index_host.py. The index and bounds are unmodified.
// The generated includes supply the actual span definition and cacheBlocker bodies.
#include "GaokunCache.h"
#include "GaokunVmFastpath.h"
#include "NativeAdrenoVmAlias.h"
#include "span.inc"
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <vector>

#define CHECK(x) do { if (!(x)) { std::fprintf(stderr, "line %d: %s\n", __LINE__, #x); std::exit(1); } } while (0)
using Span = NativeAdrenoPhysicalSpan;
using Index = NativeAdrenoPhysicalIndex<Span>;
using gkvm::Overlap;
constexpr size_t capacity = CACHE_CAPACITY;
constexpr uint32_t guard = 0xdabacafe;
constexpr uint64_t page = 4096, base = 0x100000000ULL;
static_assert(capacity == 65536);
using Spans = std::vector<Span>;

struct CountingIndex {
    const Index &real;
    mutable size_t calls = 0;
    bool overlaps(uint64_t p, uint64_t n) const {
        ++calls;
        return real.overlaps(p, n);
    }
};

static size_t queries, profiles, dropped, fallback;

// Only used to check results on bounded inputs. No production query calls this.
static bool oracle(const Spans &spans, uint64_t p, uint64_t n) {
    for (auto s : spans)
        if (p < s.physical + s.bytes && s.physical < p + n) return true;
    return false;
}

static void profile(const Spans &spans, const Spans &probes) {
    ++profiles;
    const auto saved = spans;
    std::vector<uint32_t> scratch(spans.size() + 2, guard);
    uint32_t *order = scratch.data() + 1;
    gkvm::PhysicalBounds bounds;
    CHECK(bounds.prepare(spans.data(), order, spans.size(), spans.size()));
    for (size_t i = 0; i < spans.size(); ++i) CHECK(order[i] == i);
    auto delayedOrder = scratch;
    gkvm::DeferredIndex<Span, NativeAdrenoPhysicalIndex> delayed(
        spans.data(), delayedOrder.data() + 1, spans.size());
    Index index(spans.data(), order, spans.size());
    CountingIndex counted{index};

    // Compare the compacted prefix by values, since exact duplicate IDs may tie.
    auto sorted = spans;
    std::sort(sorted.begin(), sorted.end(), [](Span a, Span b) {
        return a.physical != b.physical ? a.physical < b.physical : a.bytes < b.bytes;
    });
    size_t kept = 0;
    uint64_t high = 0;
    for (auto s : sorted) {
        if (s.physical + s.bytes <= high) continue;
        high = s.physical + s.bytes;
        CHECK(order[kept] < spans.size());
        const auto &actual = spans[order[kept++]];
        CHECK(actual.physical == s.physical && actual.bytes == s.bytes);
    }
    dropped += spans.size() - kept;
    const auto first = std::min_element(spans.begin(), spans.end(),
        [](Span a, Span b) { return a.physical < b.physical; });
    const auto last = std::max_element(spans.begin(), spans.end(),
        [](Span a, Span b) { return a.physical + a.bytes < b.physical + b.bytes; });
    const auto snapshot = scratch;
    for (int pass = 0; pass < 2; ++pass) {
        for (size_t i = 0; i < probes.size(); ++i) {
            const auto q = probes[pass ? probes.size() - 1 - i : i];
            const auto p = q.physical, n = q.bytes;
            const auto calls = counted.calls;
            const auto got = bounds.lookup(counted, p, n);
            CHECK(bounds.lookup(delayed, p, n) == got);
            ++queries;
            if (!n || p > UINT64_MAX - n) {
                CHECK(got == Overlap::Invalid && counted.calls == calls);
                continue; // Native index requires validated ends.
            }
            const bool hit = oracle(spans, p, n);
            CHECK(index.overlaps(p, n) == hit);
            CHECK(got == (hit ? Overlap::Hit : Overlap::None));
            const bool interior = spans.size() > 3 && p >= first->physical + first->bytes &&
                                  p + n <= last->physical;
            CHECK(counted.calls == calls + interior);
        }
    }
    CHECK(delayedOrder.front() == guard && delayedOrder.back() == guard);
    if (!counted.calls) {
        for (size_t i = 0; i < spans.size(); ++i) CHECK(delayedOrder[i+1] == i);
    }
    fallback += counted.calls;
    CHECK(scratch == snapshot && scratch.front() == guard && scratch.back() == guard);
    CHECK(!std::memcmp(saved.data(), spans.data(), spans.size() * sizeof(Span)));
}

static void deferredSort() {
    // Descending order makes a real sort observable. Neither invalid peers
    // nor hits in the bounding spans should consume an interior probe.
    const Span spans[] = {{0, 40, 6}, {6, 30, 4}, {10, 20, 3}, {13, 10, 4}};
    uint32_t order[4]{};
    gkvm::PhysicalBounds bounds;
    CHECK(bounds.prepare(spans, order, 4, 4));
    gkvm::DeferredIndex<Span, NativeAdrenoPhysicalIndex> index(spans, order, 4);
    for (unsigned i = 0; i < 8; ++i) {
        CHECK(bounds.lookup(index, UINT64_MAX, 1) == Overlap::Invalid);
        CHECK(bounds.lookup(index, 14, 0) == Overlap::Invalid);
        CHECK(bounds.lookup(index, 0, 10) == Overlap::None);
        CHECK(bounds.lookup(index, 46, 6) == Overlap::None);
        CHECK(bounds.lookup(index, 13, 1) == Overlap::Hit);
        CHECK(bounds.lookup(index, 40, 1) == Overlap::Hit);
    }
    CHECK(bounds.lookup(index, 14, 6) == Overlap::None);
    CHECK(bounds.lookup(index, 23, 7) == Overlap::None);
    CHECK(bounds.lookup(index, 19, 2) == Overlap::Hit);
    CHECK(bounds.lookup(index, 33, 1) == Overlap::Hit);
    for (unsigned i = 0; i < 4; ++i) CHECK(order[i] == i);
    CHECK(bounds.lookup(index, 14, 7) == Overlap::Hit);
    for (unsigned i = 0; i < 4; ++i) CHECK(order[i] == 3-i);
    for (unsigned i = 0; i < 100; ++i) {
        CHECK(bounds.lookup(index, 34, 6) == Overlap::None);
        CHECK(bounds.lookup(index, 23, 8) == Overlap::Hit);
    }
    for (unsigned i = 0; i < 4; ++i) CHECK(order[i] == 3-i);
}

static void correctness() {
    deferredSort();
    Spans probes = {{0, 0, 0}, {0, UINT64_MAX, 1}, {0, UINT64_MAX-7, 7},
                    {0, UINT64_MAX-7, 8}, {0, 0, UINT64_MAX}};
    for (uint64_t a = 0; a < 48; ++a)
        for (uint64_t b = a + 1; b <= 48; ++b) probes.push_back({0, a, b-a});
    profile({{0, 0, 1}}, probes);
    profile({{0, UINT64_MAX-31, 31}, {31, UINT64_MAX-8, 1}, {32, 0, 1}}, probes);
    // All assignments of three exact intervals to the endpoint and middle
    // roles, including ties, adjacency, holes, nesting and duplicate runs.
    const Span tiny[] = {{0, 0, 1}, {0, 2, 3}, {0, 4, 1}, {0, 4, 3},
                         {0, 5, 6}, {0, 7, 2}, {0, 12, 5}, {0, 0, 25}};
    for (auto a : tiny) {
        for (auto b : tiny) {
            profile({a, b}, probes);
            for (auto c : tiny) profile({a, b, c}, probes);
        }
    }
    // Try every input order. Spans are never sorted before bounds.prepare().
    const Spans runs = {{0, 24, 5}, {5, 8, 8}, {13, 8, 3}, {16, 9, 7},
                        {23, 16, 2}, {25, 24, 5}};
    std::array<int, 6> perm = {0, 1, 2, 3, 4, 5};
    do {
        Spans shuffled;
        for (auto i : perm) shuffled.push_back(runs[i]);
        profile(shuffled, probes);
    } while (std::next_permutation(perm.begin(), perm.end()));

    std::mt19937_64 rng(0x71a690);
    for (size_t t = 0; t < 512; ++t) {
        const auto unit = t % 2 ? page : 1;
        Spans input, qs;
        uint64_t offset = 0;
        for (size_t i = 0; i <= t % 127; ++i) {
            const uint64_t p = (rng() % 512) * unit, n = (1 + rng() % 23) * unit;
            input.push_back({offset, p, n});
            offset += n;
            qs.push_back({0, p, 1});
            qs.push_back({0, p+n, 1});
            qs.push_back({0, p+n-1, 1});
            qs.push_back({0, rng() % (540*unit), 1 + rng() % (17*unit)});
        }
        profile(input, qs);
    }
    // Large fragmented and maximally nested profiles have closed-form answers.
    for (bool nested : {false, true}) {
        Spans input;
        for (size_t j = 0; j < capacity; ++j) {
            const uint64_t i = capacity - 1 - j;
            input.push_back({j*page, base + 2*i*page, page});
        }
        if (nested) input.back().bytes = 2*capacity*page;
        const auto original = input;
        std::vector<uint32_t> scratch(capacity+2, guard);
        gkvm::PhysicalBounds bounds;
        CHECK(bounds.prepare(input.data(), scratch.data()+1, capacity, capacity));
        Index index(input.data(), scratch.data()+1, capacity);
        const auto saved = scratch;
        CHECK(scratch[1] == capacity-1);
        for (size_t i = 0; i < capacity; ++i) {
            if (!nested) CHECK(scratch[1+i] == capacity-1-i);
            for (uint64_t k : {0u, 1u}) {
                const uint64_t p = base + (2*i+k)*page;
                const bool hit = nested || !k;
                CHECK(index.overlaps(p, page) == hit);
                CHECK(bounds.lookup(index, p, page) == (hit ? Overlap::Hit : Overlap::None));
                ++queries;
            }
        }
        CHECK(saved == scratch && scratch.front() == guard && scratch.back() == guard);
        CHECK(!std::memcmp(original.data(), input.data(), capacity*sizeof(Span)));
        CHECK(!bounds.prepare(input.data(), scratch.data()+1, capacity+1, capacity));
        CHECK(bounds.lookup(index, base, page) == Overlap::Invalid);
        CHECK(saved == scratch);
    }
    std::printf("PASS small profiles=%zu discarded=%zu delegated=%zu, large=2x%zu, total probes=%zu\n",
                profiles, dropped, fallback, capacity, queries);
}

// VM fixture only supplies storage and resolved IOVA ownership. Real cacheBlocker
// runs with a single serialized owner and the same scratch for prepare and index.
struct NativeAdrenoMemory {
    const Span *data;
    size_t count;
    bool imported_;
    bool imported() const { return imported_; }
    size_t spanCount() const { return count; }
    const Span *spans() const { return data; }
};

class NativeAdrenoVm {
public:
    struct Mapping { const NativeAdrenoMemory *memory; uint64_t iova; size_t mapped_spans; };
    struct Range { uint64_t iova, physical, bytes; };
    static constexpr size_t cacheOrderCount = capacity;
    std::vector<uint32_t> scratch = std::vector<uint32_t>(capacity + 2, guard);
    uint32_t *cacheOrder_ = scratch.data() + 1;
    size_t import_spans_[16]{}, high_ = 0;
    Mapping mappings_[64]{};
    std::vector<Range> ranges_;
    std::vector<unsigned> owners;
    size_t firstPage = 1;
    void add(uint64_t p, uint64_t n, unsigned owner) {
        ranges_.push_back({(ranges_.size()+firstPage)*page, p, n});
        owners.push_back(owner);
    }
    size_t spanCount() const { return ranges_.size(); }
    size_t rangeAt(uint64_t iova) const { return size_t(iova / page - firstPage); }
    unsigned handleAt(uint64_t iova) const { return owners.at(rangeAt(iova)); }
    const Mapping *find(unsigned handle) const {
        CHECK(handle <= 64);
        return handle ? &mappings_[handle - 1] : nullptr;
    }
    uint32_t cacheBlocker(const NativeAdrenoMemory *, const Mapping * = nullptr, uint32_t * = nullptr) const;
#if HAVE_BASELINE
    uint32_t baseline(const NativeAdrenoMemory *, const Mapping * = nullptr, uint32_t * = nullptr) const;
#endif
};
#include "blocker.inc"

static void integration() {
    NativeAdrenoVm vm;
    const Span runs[] = {{0, 8*page, page}, {page, 2*page, page}, {2*page, 2*page, page}};
    NativeAdrenoMemory mem{runs, 3, true};
    auto both = [&](uint32_t expected, uint32_t lo, uint32_t hi,
                    const NativeAdrenoVm::Mapping *self = nullptr) {
        uint32_t bits[] = {0, 0};
        CHECK(vm.cacheBlocker(&mem, self) == expected);
        CHECK(vm.cacheBlocker(&mem, self, bits) == expected);
        CHECK(bits[0] == lo && bits[1] == hi);
#if HAVE_BASELINE
        uint32_t old[] = {0, 0};
        CHECK(vm.baseline(&mem, self) == expected);
        CHECK(vm.baseline(&mem, self, old) == expected);
        CHECK(old[0] == lo && old[1] == hi);
#endif
        CHECK(vm.scratch.front() == guard && vm.scratch.back() == guard);
    };
    both(0, 0, 0);
    CHECK(std::all_of(vm.scratch.begin(), vm.scratch.end(), [](auto w) { return w == guard; }));
    vm.add(3*page, page, 1);
    vm.add(7*page, page, 2);
    both(0, 0, 0);
    const NativeAdrenoVm::Mapping self{&mem, 3*page, 3};
    for (auto s : runs) vm.add(s.physical, s.bytes, 7);
    both(0, 0, 0, &self);
    vm.add(8*page, page, 34);
    vm.add(2*page, page, 3);
    both(34, 4, 2, &self);
    both(7, 68, 2);
    auto badSelf = self;
    --badSelf.mapped_spans;
    both(UINT32_MAX, 0, 0, &badSelf);
    vm.owners[5] = 0; // fixed peer
    both(UINT32_MAX, 0, 0, &self);
    vm.ranges_[5].bytes = 0;
    CHECK(vm.cacheBlocker(&mem, &self) == UINT32_MAX);
    vm.ranges_[5] = {6*page, UINT64_MAX-4, 5};
    CHECK(vm.cacheBlocker(&mem, &self) == UINT32_MAX);
    // Without a mark buffer, a real earlier hit ends the scan. A full mark
    // pass encounters the later invalid range and must fall back.
    CHECK(vm.cacheBlocker(&mem) == 7);
    uint32_t partial[2]{};
    CHECK(vm.cacheBlocker(&mem, nullptr, partial) == UINT32_MAX && partial[0] == 64);

    mem.imported_ = false;
    const Span other[] = {{0, page, page}, {page, 2*page, page}};
    NativeAdrenoMemory peer{other, 2, true};
    vm.mappings_[0] = {&mem, page, 3}; // owned peer is ignored
    vm.mappings_[2] = {&peer, 4*page, 2};
    vm.mappings_[33] = {&peer, 6*page, 2};
    vm.high_ = 34;
    vm.import_spans_[15] = 4;
    both(3, 4, 2);
    peer.count = 1;
    both(0, 0, 0);
    peer.count = 0;
    CHECK(vm.cacheBlocker(&mem) == UINT32_MAX);
    peer.count = 2;
    peer.data = nullptr;
    CHECK(vm.cacheBlocker(&mem) == UINT32_MAX);
    CHECK(vm.cacheBlocker(nullptr) == UINT32_MAX);
    const Span bad[] = {{0, 5, 4}, {4, UINT64_MAX, 1}};
    mem = {bad, 2, false};
    CHECK(vm.cacheBlocker(&mem) == UINT32_MAX);
    vm.import_spans_[15] = 0;
    const auto snapshot = vm.scratch;
    CHECK(vm.cacheBlocker(&mem) == UINT32_MAX);
#if HAVE_BASELINE
    CHECK(vm.baseline(&mem) == 0); // old no-peer path accepted a wrapping last span
#endif
    mem = {runs, capacity+1, false};
    CHECK(vm.cacheBlocker(&mem) == UINT32_MAX);
    mem = {nullptr, 1, true};
    CHECK(vm.cacheBlocker(&mem) == UINT32_MAX);
    mem = {runs, 0, true};
    CHECK(vm.cacheBlocker(&mem) == UINT32_MAX);
    vm.cacheOrder_ = nullptr;
    mem.count = 3;
    CHECK(vm.cacheBlocker(&mem) == UINT32_MAX);
    CHECK(vm.scratch == snapshot);
    std::puts("PASS extracted cacheBlocker: imported/owned, self, fixed, marks, invalid, no peers");
}

// Exercise the complete blocker -> record -> retire -> recheck chain. Only the
// VM bookkeeping around the calls is modeled. Erasing the first live range
// changes the vector index of the imported mapping, never its IOVA.
static void retirement() {
    Spans spans;
    for (size_t i = capacity; i-- > 0;) {
        // Descending, with one duplicate at the interior hit and gaps on both sides.
        spans.push_back({spans.size()*page, base + 2*(i == 1 ? 2 : i)*page, page});
    }
    const Span a{0, base + 4*page, page}, gap{0, base + 5*page, page}, c{0, base, page};
    const NativeAdrenoMemory prior{&a, 1, false}, imported{spans.data(), spans.size(), true},
                             adjacent{&gap, 1, false}, last{&c, 1, false};
    const auto scenario = [&](auto fn) {
        NativeAdrenoVm vm;
        // Same order/blockers/bits layout as cache-scope.patch, scaled to 64 slots.
        constexpr size_t slots = 64;
        vm.scratch.resize(capacity + slots + 2 + 2, guard);
        vm.cacheOrder_ = vm.scratch.data()+1;
        auto *blockers = vm.cacheOrder_ + capacity;
        auto *bits = blockers + slots;
        std::fill_n(blockers, slots+2, 0u);
        unsigned count = 0, overflow = 0;
        auto publish = [&](size_t slot, const NativeAdrenoMemory &mem, uint32_t expected) {
            auto blocker = (vm.*fn)(&mem, nullptr, nullptr);
            CHECK(blocker == expected);
            auto &m = vm.mappings_[slot];
            m = {&mem, (vm.firstPage + vm.spanCount())*page, mem.count};
            vm.high_ = std::max(vm.high_, slot+1);
            for (size_t i = 0; i < mem.count; ++i)
                vm.add(mem.data[i].physical, mem.data[i].bytes, unsigned(slot+1));
            if (mem.imported()) vm.import_spans_[15] += mem.count;
            if (blocker && blocker != UINT32_MAX) blocker = (vm.*fn)(&mem, &m, bits);
            CHECK(blocker == expected);
            gkcache::recordAlias(blockers, bits, count, overflow, slot, blocker);
        };
        auto state = [&](uint32_t expectedB, uint32_t expectedC, uint32_t low, uint32_t high) {
            CHECK(blockers[32] == expectedB);
            CHECK(blockers[63] == expectedC);
            for (size_t i = 0; i < slots; ++i)
                if (i != 32 && i != 63) CHECK(blockers[i] == 0);
            CHECK(bits[0] == low && bits[1] == high);
            CHECK(count == unsigned(expectedB != 0) + unsigned(expectedC != 0) && !overflow);
            CHECK(vm.scratch.front() == guard && vm.scratch.back() == guard);
        };
        auto retire = [&](size_t slot) {
            const auto &m = vm.mappings_[slot];
            CHECK(m.memory && !m.memory->imported() && m.mapped_spans == 1);
            const size_t at = vm.rangeAt(m.iova);
            CHECK(at < vm.spanCount() && (at == 0 || at+1 == vm.spanCount()));
            CHECK(vm.owners[at] == slot+1);
            vm.ranges_.erase(vm.ranges_.begin()+at);
            vm.owners.erase(vm.owners.begin()+at);
            if (!at) ++vm.firstPage;
            vm.mappings_[slot] = {};
            gkcache::retireAliases(blockers, bits, count, overflow, slot, vm.mappings_,
                vm.high_, slots, [&](const auto &peer, uint32_t *marks) {
                    return (vm.*fn)(peer.memory, &peer, marks);
                });
            while (vm.high_ && !vm.mappings_[vm.high_-1].memory) --vm.high_;
        };
        publish(31, prior, 0);
        publish(32, imported, 32);
        state(32, 0, 0x80000000u, 1);
        publish(0, adjacent, 0);
        publish(63, last, 33);
        state(32, 33, 0x80000000u, 0x80000001u);
        retire(31);
        CHECK(vm.rangeAt(vm.mappings_[32].iova) == 0);
        state(64, 33, 0, 0x80000001u);
        retire(63);
        state(0, 0, 0, 0);
        // The imported object's self-alias and an exactly adjacent peer remain.
        CHECK(vm.spanCount() == capacity + 1);
        CHECK((vm.*fn)(&imported, &vm.mappings_[32], nullptr) == 0);
        CHECK((vm.*fn)(&adjacent, &vm.mappings_[0], nullptr) == 0);
        state(0, 0, 0, 0);
    };
    scenario(&NativeAdrenoVm::cacheBlocker);
#if HAVE_BASELINE
    scenario(&NativeAdrenoVm::baseline);
#endif
    std::puts("PASS capacity retirement: slot 31 -> 63 -> none, self at index zero, adjacent peer");
}

#if HAVE_BASELINE
using Clock = std::chrono::steady_clock;
static volatile uint32_t sink;
enum class Shape { Empty, Outside, Edge, Hole, Hit, Mixed, First, Nested, Interior, InteriorGap };

static void measure(const char *label, Shape shape, size_t n, size_t q, int repeats) {
    NativeAdrenoVm vm;
    Spans spans;
    std::mt19937_64 rng(71);
    for (size_t i = 0; i < n; ++i) spans.push_back({0, base + i*2*page, page});
    if (shape == Shape::Nested) spans[0].bytes = 2*n*page;
    std::shuffle(spans.begin(), spans.end(), rng);
    uint64_t offset = 0;
    for (auto &s : spans) {
        s.offset = offset;
        offset += s.bytes;
    }
    NativeAdrenoMemory mem{spans.data(), n, true};
    size_t hits = 0;
    for (size_t i = 0; i < q; ++i) {
        uint64_t p = base + (1 + rng() % (n-2))*2*page;
        switch (shape) {
            case Shape::Empty: CHECK(false); break;
            case Shape::Outside: p = i%2 ? base-page : base+2*n*page; break;
            case Shape::Edge: p = i%2 ? base : base+(n-1)*2*page; break;
            case Shape::Hole: p += page; break;
            case Shape::Nested: case Shape::Hit: break;
            case Shape::Mixed: if (i%2) p += page; else p = base-page; break;
            case Shape::First: p = base; break;
            case Shape::Interior: break;
            case Shape::InteriorGap: p += page; break;
        }
        if (p >= base && p < base+2*n*page && (p-base)%(2*page) == 0) ++hits;
        vm.add(p, page, 1);
    }
    const uint32_t want = hits ? 1 : 0;
    // Use mark mode to visit every range even when all queries hit.
    const auto batch = [&](bool fast, int count) {
        uint32_t acc = 0, mask[2]{};
        auto *mark = (shape == Shape::First || shape == Shape::Interior ||
                      shape == Shape::InteriorGap) ? nullptr : mask;
        const auto start = Clock::now();
        for (int i = 0; i < count; ++i) {
            acc += fast ? vm.cacheBlocker(&mem, nullptr, mark) : vm.baseline(&mem, nullptr, mark);
        }
        const auto elapsed = std::chrono::duration<double, std::micro>(Clock::now()-start).count();
        sink = acc;
        CHECK(acc == want*count && (!mark || mask[0] == want));
        CHECK(vm.scratch.front() == guard && vm.scratch.back() == guard);
        return elapsed / count;
    };
    batch(false, 1);
    batch(true, 1);
    std::array<double, 11> old, fresh, ratios;
    for (size_t r = 0; r < old.size(); ++r) {
        if (r%2) fresh[r] = batch(true, repeats);
        old[r] = batch(false, repeats);
        if (!(r%2)) fresh[r] = batch(true, repeats);
        ratios[r] = old[r] / fresh[r];
    }
    std::sort(old.begin(), old.end());
    std::sort(fresh.begin(), fresh.end());
    std::sort(ratios.begin(), ratios.end());
    std::printf("%-11s %5zu %6zu %6zu %5d %11.4f %11.4f %8.4f [%8.4f,%8.4f]\n",
                label, n, q, hits, repeats, old[5], fresh[5], ratios[5], ratios[2], ratios[8]);
}

static void benchmarks() {
    std::puts("case            n      q   hits batch      old_us      new_us   ratio    [p25,p75]");
    measure("no-peers", Shape::Empty, capacity, 0, 256);
    measure("outside", Shape::Outside, 4096, 65536, 4);
    measure("endpoints", Shape::Edge, 4096, 65536, 4);
    measure("holes", Shape::Hole, 4096, 65536, 2);
    measure("hits", Shape::Hit, 4096, 65536, 2);
    measure("nested-hit", Shape::Nested, 4096, 65536, 4);
    measure("tiny-holes", Shape::Hole, 3, 65536, 8);
    measure("mixed-miss", Shape::Mixed, 4096, 65536, 3);
    measure("first-hit", Shape::First, 4096, 1, 10);
    measure("inside", Shape::Interior, 4096, 1, 10);
    measure("inside-hole", Shape::InteriorGap, 4096, 1, 10);
    measure("few-peers", Shape::InteriorGap, 4096, 4, 10);
    measure("many-peers", Shape::InteriorGap, 4096, 100, 4);
    measure("max-outside", Shape::Outside, capacity, 65536, 1);
    measure("max-holes", Shape::Hole, capacity, 65536, 1);
}
#endif

int main(int argc, char **argv) {
    correctness();
    integration();
    retirement();
#if HAVE_BASELINE
    if (argc == 2 && !std::strcmp(argv[1], "--bench")) benchmarks();
#else
    (void)argc;
    (void)argv;
#endif
}
