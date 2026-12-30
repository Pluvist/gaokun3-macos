// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure helpers for A690 physical-segment stepping (BoImport/BoAlloc) and
// zero-overlap exclusive SMMU mapping promotion (BoMap).
// Tested standalone under ASan/UBSan in tests/gaokun_vm_fastpath_host.cpp.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace gkvm {

// Compute the largest 4 KiB-aligned contiguous step from a single
// IOMemoryDescriptor::getPhysicalSegment() result within [offset, bytes)
// and within the SMMU output physical address limit.
inline bool stepSegment(size_t offset, size_t bytes, uint64_t physical,
                        uint64_t length, uint64_t limit, size_t &stepOut) {
    stepOut = 0;
    if (offset >= bytes || ((offset | bytes) & 4095u)) return false;
    if (!physical || (physical & 4095u) || length < 4096u) return false;
    const size_t left = bytes - offset;
    const uint64_t clamped = length > left ? uint64_t(left) : length;
    const size_t step = size_t(clamped) & ~size_t(4095u);
    if (step < 4096u || physical >= limit || uint64_t(step) > limit - physical)
        return false;
    stepOut = step;
    return true;
}

// Coalesce or append a validated contiguous physical run into a span array.
// Produces the exact same span array as 4 KiB-by-4 KiB stepping.
template <class Span>
inline bool appendSpan(Span *spans, size_t &count, size_t capacity,
                       size_t offset, uint64_t physical, size_t step) {
    if (!spans || count > capacity || !step || (step & 4095u)) return false;
    if (count) {
        auto &prev = spans[count - 1];
        if (prev.offset + prev.bytes == offset &&
            prev.physical + prev.bytes == physical) {
            prev.bytes += step;
            return true;
        }
    }
    if (count >= capacity) return false;
    spans[count++] = {offset, physical, step};
    return true;
}

// The allocation/import loops append successive logical ranges. Physical
// addresses may be unordered or repeat. Seek using only the logical start,
// so each cache slice can walk its own range without scanning the prefix.
template <class Spans>
inline size_t spanAt(const Spans &spans, size_t count, size_t offset) {
    if (!offset || count < 2 || offset < spans[0].bytes) return 0;
    size_t first = 0;
    while (count - first > 1) {
        const size_t mid = first + (count - first) / 2;
        if (spans[mid].offset <= offset) first = mid;
        else count = mid;
    }
    return first;
}

enum class Overlap { Invalid, None, Hit };

constexpr bool validPhysicalRange(uint64_t physical, uint64_t bytes) {
    return bytes && bytes <= UINT64_MAX - physical;
}

// No peers means no sorting or scratch writes. A zero blocker still requires
// nonempty, nonwrapping spans, even when the VM is currently empty.
template <class Span>
inline bool validPhysicalSpans(const Span *spans, size_t count) {
    if (!spans || !count) return false;
    for (size_t i = 0; i < count; ++i)
        if (!validPhysicalRange(spans[i].physical, spans[i].bytes)) return false;
    return true;
}

// Bound just this lookup's immutable spans while filling the existing scratch.
// NativeAdrenoPhysicalIndex may reorder or compact that scratch afterwards.
class PhysicalBounds {
    uint64_t low_ = UINT64_MAX, high_ = 0;
    uint64_t firstEnd_ = 0, lastStart_ = 0;
    uint64_t middleStart_ = 0, middleEnd_ = 0;
    bool inline_ = false;
public:
    template <class Span>
    bool prepare(const Span *spans, uint32_t *order, size_t count, size_t capacity) {
        *this = {};
        if (!spans || !order || !count || count > capacity || count > UINT32_MAX)
            return false;
        uint64_t low = UINT64_MAX, high = 0;
        size_t first = 0, last = 0;
        for (size_t i = 0; i < count; ++i) {
            const auto &s = spans[i];
            if (!validPhysicalRange(s.physical, s.bytes)) return false;
            if (s.physical < low) {
                low = s.physical;
                first = i;
            }
            if (s.physical + s.bytes > high) {
                high = s.physical + s.bytes;
                last = i;
            }
            order[i] = uint32_t(i);
        }
        low_ = low;
        high_ = high;
        firstEnd_ = low + spans[first].bytes;
        lastStart_ = spans[last].physical;
        // The two boundary spans leave at most one other span in a
        // three-run allocation. Keep that interval without building a tree.
        inline_ = count <= 3;
        if (count == 3 && first != last) {
            const auto &s = spans[3 - first - last]; // indices sum to 0+1+2
            middleStart_ = s.physical;
            middleEnd_ = s.physical + s.bytes;
        }
        return true;
    }

    template <class Index>
    Overlap lookup(Index &index, uint64_t physical, uint64_t bytes) const {
        if (!high_ || !validPhysicalRange(physical, bytes)) return Overlap::Invalid;
        const uint64_t end = physical + bytes;
        if (physical >= high_ || end <= low_) return Overlap::None;
        // We already intersect the bounding interval. Only the two actual
        // boundary spans can prove an immediate hit, never the gap between.
        if (physical < firstEnd_ || end > lastStart_) return Overlap::Hit;
        if (inline_)
            return physical < middleEnd_ && end > middleStart_ ? Overlap::Hit : Overlap::None;
        return index.overlaps(physical, bytes) ? Overlap::Hit : Overlap::None;
    }
};

// The envelope often resolves all peers without a single binary search.
// Check a few interior peers directly before paying for a heapsort. The empty
// index constructor does not read or write scratch. Both objects are local
// to the current serialized cacheBlocker call.
template <class Span, template <class> class Index>
class DeferredIndex {
    const Span *spans_;
    uint32_t *order_;
    size_t pending_;
    unsigned probes_ = 0;
    Index<Span> index_;
public:
    DeferredIndex(const Span *spans, uint32_t *order, size_t count)
        : spans_(spans), order_(order), pending_(count), index_(spans, order, 0) {}

    bool overlaps(uint64_t physical, uint64_t bytes) {
        if (pending_) {
            // A mapping check often stops after its first alias. Bound the
            // extra work to four linear passes even on a long list of gaps.
            if (probes_++ < 4) {
                for (size_t i = 0; i < pending_; ++i) {
                    const auto &s = spans_[i];
                    if (physical < s.physical + s.bytes && s.physical < physical + bytes)
                        return true;
                }
                return false;
            }
            index_ = Index<Span>(spans_, order_, pending_);
            pending_ = 0;
        }
        return index_.overlaps(physical, bytes);
    }
};

// When NativeAdrenoVm::cacheBlocker(memory) returns 0 for an imported BO
// (with a prepared cacheOrder_ scratch buffer), it has already checked every
// live range in both lower and upper regions (all classes, owned/imported,
// fixed CP and scanout) and proved zero physical overlap. That satisfies the
// ArmSmmu4KLiveMapContextBatchExclusive precondition (self-aliases within
// the new mapping remain checked by ArmSmmu4KLive).
constexpr bool promoteExclusive(bool baseExclusive, bool hasCacheIndex,
                                bool imported, uint32_t blocker) {
    return baseExclusive || (hasCacheIndex && imported && blocker == 0u);
}

} // namespace gkvm
