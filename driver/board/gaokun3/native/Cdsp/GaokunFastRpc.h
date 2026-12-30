// SPDX-License-Identifier: BSD-2-Clause-Patent
// Inline SMQ v2 subset adapted from sqlsec/Snapdragon-Hackintosh 287888c,
// tools/stage1-kc/{native-cdsp/X1ECdspCore,native-display/X1EFastRpcCore}.{c,h}.
// Context format from X1ECdspService.cpp muxSubmitInvoke. This is a relocatable
// image (base zero), never a device submission. No platform address is inferred.
#ifndef GAOKUN_FAST_RPC_H
#define GAOKUN_FAST_RPC_H

#include <stddef.h>
#include <stdint.h>
#if __STDC_HOSTED__
#include <atomic>
#endif

namespace gkcdsp {

constexpr size_t kMaxBuffers = 8;
constexpr size_t kControlLimit = 65536;
constexpr size_t kMessageBytes = 40;

struct Bytes { const uint8_t *data; size_t size; };
struct Buffer { uint8_t *data; size_t size; };

// Trusted application binding and fixed method signature, never a user ABI.
// The owner must verify module ownership and reserve one slot per outstanding
// invoke on the same channel. No public lookup or session setup is performed.
struct Application {
    int32_t client;
    uint32_t module;
    uint32_t slot;       // one-based, as in the reference mux
};
struct Method {
    uint32_t number;
    size_t inputs, outputs;
    size_t lengths[kMaxBuffers]; // inputs first, then outputs
};

enum class Status {
    Ok, Busy, Unsupported, InvalidBuffer, NoSpace, Exhausted,
    Idle, Malformed, Mismatch, RemoteError, BadMetadata
};
struct Completion { Status status; int32_t retval; };

namespace detail {
inline void put(uint8_t *p, uint64_t v, unsigned width) {
    for (unsigned i = 0; i < width; ++i) p[i] = uint8_t(v >> (8 * i));
}
inline uint64_t get(const uint8_t *p, unsigned width) {
    uint64_t v = 0;
    for (unsigned i = 0; i < width; ++i) v |= uint64_t(p[i]) << (8 * i);
    return v;
}
inline size_t roundUp(size_t v, size_t alignment) {
    return (v + alignment - 1) & ~(alignment - 1);
}
inline bool overlaps(const void *a, size_t n, const void *b, size_t m) {
    const auto x = reinterpret_cast<uintptr_t>(a), y = reinterpret_cast<uintptr_t>(b);
    return x <= y ? y - x < n : x - y < m;
}
inline bool valid(const void *p, size_t n) {
    return p && n && n - 1 <= UINTPTR_MAX - reinterpret_cast<uintptr_t>(p);
}

// One non-recycling sequence across instances, including cancellation and
// reconstruction. Exhaustion is permanent. Relaxed ordering only allocates IDs:
// the channel owner serializes each slot and synchronizes control-buffer access.
constexpr uint64_t kLastSequence = UINT64_MAX >> 16;
class Sequence {
#if __STDC_HOSTED__
    std::atomic<uint64_t> next_;
#else
    uint64_t next_; // Clang/GCC freestanding, no libc++ dependency
#endif
public:
    explicit constexpr Sequence(uint64_t first) : next_(first) {}
    Sequence(const Sequence &) = delete;
    Sequence &operator=(const Sequence &) = delete;
    // A true result is permanent. A false result reserves nothing.
    bool past(uint64_t last) const {
#if __STDC_HOSTED__
        return next_.load(std::memory_order_relaxed) > last;
#else
        return __atomic_load_n(&next_, __ATOMIC_RELAXED) > last;
#endif
    }
    // Resume inside a durably reserved range after a producer restart. This
    // process-wide floor can only move forward. Callers must still check the
    // upper bound on each allocation because other slots share this sequence.
    bool resume(uint64_t first, uint64_t last) {
        if (!first || first > last || last > kLastSequence) return false;
#if __STDC_HOSTED__
        auto v = next_.load(std::memory_order_relaxed);
        while (v && v < first)
            if (next_.compare_exchange_weak(v, first, std::memory_order_relaxed)) return true;
#else
        auto v = __atomic_load_n(&next_, __ATOMIC_RELAXED);
        while (v && v < first)
            if (__atomic_compare_exchange_n(&next_, &v, first, true,
                                            __ATOMIC_RELAXED, __ATOMIC_RELAXED)) return true;
#endif
        return v && v <= last;
    }
    uint64_t take() {
#if __STDC_HOSTED__
        auto v = next_.load(std::memory_order_relaxed);
        while (v && v <= kLastSequence)
            if (next_.compare_exchange_weak(v, v + 1, std::memory_order_relaxed)) return v;
#else
        auto v = __atomic_load_n(&next_, __ATOMIC_RELAXED);
        while (v && v <= kLastSequence)
            if (__atomic_compare_exchange_n(&next_, &v, v + 1, true,
                                            __ATOMIC_RELAXED, __ATOMIC_RELAXED)) return v;
#endif
        return 0;
    }
};
inline Sequence sequences{1};
} // namespace detail

// Non-owning, one outstanding call. Keep control alive and exclusively owned
// through synchronized completion or explicit acknowledgement of quiescence.
// Authentication, memory lifetime and quiescence remain transport duties.
class FastRpc {
    const Application app_;
    struct Arg { size_t offset, size; };
    Arg args_[kMaxBuffers]{};
    size_t inputs_ = 0, total_ = 0;
    uint8_t message_[kMessageBytes]{};
    uint8_t *control_ = nullptr;
    uint64_t context_ = 0;

    // Remote args, invoke-buffer list and page descriptors are separate arrays.
    // Reconstruct each descriptor from host state on reply, never follow it.
    bool descriptors(uint8_t *control, bool check) const {
        for (size_t i = 0; i < total_; ++i) {
            const auto a = args_[i];
            const size_t page = a.offset & ~size_t(4095);
            const size_t span = detail::roundUp(a.offset + a.size, 4096) - page;
            auto field = [&](size_t off, uint64_t v, unsigned width = 8) {
                if (check) return detail::get(control + off, width) == v;
                detail::put(control + off, v, width);
                return true;
            };
            const size_t list = 16 * total_ + 8 * i;
            const size_t pages = 24 * total_ + 16 * i;
            if (!field(16 * i, a.offset) || !field(16 * i + 8, a.size) ||
                !field(list, 1, 4) || !field(list + 4, i, 4) ||
                !field(pages, page) || !field(pages + 8, span)) return false;
        }
        if (check) {
            // No fd, CRC or poll extensions in this profile.
            for (size_t i = 40 * total_; i < args_[0].offset; ++i)
                if (control[i]) return false;
        }
        return true;
    }

public:
    explicit FastRpc(Application app) : app_(app) {}
    FastRpc(const FastRpc &) = delete;
    FastRpc &operator=(const FastRpc &) = delete;

    // Save this ID by value when arming callbacks. The message view expires
    // on completion/cancel. A cancelled slot keeps its ID but drops all access
    // to the control image until its owner confirms that old writers stopped.
    uint64_t pendingId() const { return control_ ? context_ : 0; }
    Bytes message() const {
        return pendingId() ? Bytes{message_, sizeof(message_)} : Bytes{};
    }
    bool cancel(uint64_t id) {
        if (!id || id != pendingId()) return false;
        control_ = nullptr;
        return true;
    }
    bool resetAfterDrain(uint64_t id) {
        if (!id || control_ || context_ != id) return false;
        context_ = 0;
        return true;
    }

    Status begin(int32_t tid, const Method &method, const Bytes *in, size_t count,
                 Buffer control) {
        using namespace detail;
        if (context_) return Status::Busy;
        // Exclude the entire low static-service range conservatively. Numeric
        // filtering alone cannot establish that a module belongs to the app.
        if (app_.client <= 1 || app_.module < 256 || app_.module == UINT32_MAX ||
            !app_.slot || app_.slot > 64 || tid <= 0 || method.number > 31 ||
            method.inputs > kMaxBuffers || method.outputs > kMaxBuffers - method.inputs ||
            !(method.inputs + method.outputs)) return Status::Unsupported;
        if (count != method.inputs || (count && !valid(in, count * sizeof(*in))) ||
            !valid(control.data, control.size) ||
            overlaps(control.data, control.size, this, sizeof(*this)) ||
            overlaps(control.data, control.size, &method, sizeof(method)) ||
            (count && overlaps(control.data, control.size, in, count * sizeof(*in))))
            return Status::InvalidBuffer;

        total_ = count + method.outputs;
        inputs_ = count;
        // fdlist[16], crclist[64], poll word. All arithmetic is bounded by
        // eight descriptors and a 64 KiB control image before rounding.
        size_t end = 40 * total_ + 16 * 8 + 64 * 4 + 4;
        for (size_t i = 0; i < total_; ++i) {
            const auto len = method.lengths[i];
            const auto off = roundUp(end, 128);
            if (!len) return Status::Unsupported;
            if (off > kControlLimit || len > kControlLimit - off) return Status::NoSpace;
            if (i < count && (in[i].size != len || !valid(in[i].data, len) ||
                overlaps(control.data, control.size, in[i].data, len) ||
                overlaps(this, sizeof(*this), in[i].data, len))) return Status::InvalidBuffer;
            args_[i] = {off, len};
            end = off + len;
        }
        const auto size = roundUp(end, 4096);
        if (size > control.size) return Status::NoSpace;
        const auto seq = sequences.take();
        if (!seq) return Status::Exhausted;
        context_ = (seq << 16) | (uint64_t(app_.slot) << 8) | 1; // user PD only
        control_ = control.data;
        descriptors(control_, false);
        // Descriptors and inputs fully overwrite their spans. Clear every
        // gap, all output storage and the page tail before publication.
        auto *const dst = control_;
        size_t cursor = 40 * total_;
        for (size_t i = 0; i < count; ++i) {
            const auto a = args_[i];
            const auto *src = in[i].data;
            while (cursor < a.offset) dst[cursor++] = 0;
            for (size_t j = 0; j < a.size; ++j) dst[cursor++] = src[j];
        }
        while (cursor < size) dst[cursor++] = 0;

        const uint32_t sc = (method.number << 24) | (uint32_t(count) << 16) |
                            (uint32_t(method.outputs) << 8);
        put(message_, uint32_t(app_.client), 4);
        put(message_ + 4, uint32_t(tid), 4);
        put(message_ + 8, context_, 8);
        put(message_ + 16, app_.module, 4);
        put(message_ + 20, sc, 4);
        put(message_ + 24, 0, 8); // unresolved control base
        put(message_ + 32, size, 8);
        return Status::Ok;
    }

    // Only a canonical, fully matching reply consumes the pending context.
    // Matched errors are terminal. Validate every destination before any copy.
    Completion finish(Bytes reply, const Buffer *out, size_t count) {
        using namespace detail;
        if (!pendingId()) return {Status::Idle, 0};
        const size_t size = size_t(get(message_ + 32, 8));
        if ((reply.size != 12 && reply.size != 16) || !valid(reply.data, reply.size) ||
            overlaps(reply.data, reply.size, control_, size) ||
            overlaps(reply.data, reply.size, this, sizeof(*this)) ||
            (reply.size == 16 && get(reply.data + 12, 4))) return {Status::Malformed, 0};
        if (get(reply.data, 8) != context_) return {Status::Mismatch, 0};
        const auto raw = get(reply.data + 8, 4);
        const auto rc = int32_t(int64_t(raw) - (raw > INT32_MAX ? INT64_C(4294967296) : 0));
        auto *control = control_;
        context_ = 0;
        control_ = nullptr;
        if (rc) return {Status::RemoteError, rc};
        if (!descriptors(control, true)) return {Status::BadMetadata, 0};
        if (count != total_ - inputs_ || (count &&
            (!valid(out, count * sizeof(*out)) ||
             overlaps(out, count * sizeof(*out), control, size) ||
             overlaps(out, count * sizeof(*out), this, sizeof(*this)) ||
             overlaps(out, count * sizeof(*out), reply.data, reply.size))))
            return {Status::InvalidBuffer, 0};
        for (size_t i = 0; i < count; ++i) {
            const auto b = out[i];
            if (b.size != args_[inputs_ + i].size || !valid(b.data, b.size) ||
                overlaps(b.data, b.size, control, size) ||
                overlaps(b.data, b.size, this, sizeof(*this)) ||
                overlaps(b.data, b.size, out, count * sizeof(*out)) ||
                overlaps(b.data, b.size, reply.data, reply.size)) return {Status::InvalidBuffer, 0};
            for (size_t j = 0; j < i; ++j)
                if (overlaps(b.data, b.size, out[j].data, out[j].size))
                    return {Status::InvalidBuffer, 0};
        }
        for (size_t i = 0; i < count; ++i)
            for (size_t j = 0; j < out[i].size; ++j)
                out[i].data[j] = control[args_[inputs_ + i].offset + j];
        return {Status::Ok, 0};
    }
};
} // namespace gkcdsp
#endif
