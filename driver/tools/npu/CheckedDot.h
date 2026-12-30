// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

#include <stddef.h>
#include <stdint.h>
#include "DnkDot4.h"

// User-space verifier for returned DNK4 v1 tiles. No transport or device calls.
// Layout and capability contract: DnkDot4.h (BSD-2-Clause-Patent).
namespace checked_dot {
constexpr size_t kTile = dnk::kBytes;
constexpr size_t kLanes = dnk::kLanes;
constexpr size_t kMaxRows = 32; // Local bound on saved expectations, not a device limit.

struct Bytes {
    const uint8_t *data;
    size_t size;
};

// Host snapshots only. Each row has 128 active bytes. Padding is allowed
// between rows, never after the last one. Strides and sizes are byte counts.
struct Rows {
    Bytes span;
    size_t stride;
};

// Supplied by a trusted local capability query, independently of the reply.
// Unknown properties are zero. The descriptor alone proves no hardware identity.
struct Evidence {
    uint32_t socId;
    bool local;
    bool applicationCdsp;
    unsigned arch;
    unsigned hvxArch;
    unsigned hvxBytes;
    bool signedVrmpy;
    Bytes descriptor;
};

struct Ticket {
    uint64_t epoch;
    uint64_t sequence;
};

enum class Status : uint8_t {
    Unavailable, Unsupported, Ready, Busy, InvalidInput, Pending, Stale,
    TimedOut, ClockError, Cancelled, Failed, Crashed, InvalidReply,
    Mismatch, Verified
};

struct Submission {
    Status status;
    Ticket ticket; // Only Pending issues a nonzero ticket.
};

enum class Outcome : uint8_t { Failed, Completed, Unavailable, Crashed };

struct Returned {
    Ticket ticket;
    Outcome outcome;
    Bytes descriptor;
    size_t rows;
    Rows output; // 32 little-endian signed int32 words per row.
};

// Serialized calls by one owner. Host views must be live, readable and stable
// for the call. No user buffers, function pointers or reply objects are retained.
// Times are from the owner's monotonic clock, never returned device timestamps.
class Dispatcher final {
public:
    // On process restart pass the previous durable high-water mark. Reserve a
    // strictly newer epoch durably upstream BEFORE exposing any new ticket.
    explicit Dispatcher(uint64_t previousEpoch) noexcept : epoch_(previousEpoch) {}
    Dispatcher(const Dispatcher &) = delete;
    Dispatcher &operator=(const Dispatcher &) = delete;

    Status attach(const Evidence *e, uint64_t epoch, uint64_t now) noexcept {
        if (online_)
            return Status::Busy;
        if (!e)
            return Status::Unavailable;
        if (epoch <= epoch_)
            return Status::Stale;
        const dnk::Caps capabilities{e->socId, e->applicationCdsp, e->arch,
                                     e->hvxArch, e->hvxBytes, e->signedVrmpy};
        if (!e->local) return Status::Unsupported;
        const auto variant = dnk::select(capabilities, e->descriptor.data, e->descriptor.size);
        if (variant == dnk::Variant::Reject) return Status::Unsupported;
        hvx_ = variant == dnk::Variant::Hvx128;
        online_ = true;
        epoch_ = epoch;
        sequence_ = 0;
        last_ = now;
        return Status::Ready;
    }

    // On loss of the producer all outstanding work is abandoned, never retried.
    void disconnect() noexcept {
        online_ = false;
        finish(Status::Unavailable);
    }

    Status poll(uint64_t now) noexcept {
        if (!online_)
            return Status::Unavailable;
        if (now < last_) {
            disconnect();
            return Status::ClockError;
        }
        last_ = now;
        if (!rows_)
            return Status::Ready;
        return now >= deadline_ ? finish(Status::TimedOut) : Status::Pending;
    }

    // Freeze expected values before the owner can reuse or change its inputs.
    Submission begin(size_t rows, Rows a, Rows b, uint64_t now, uint64_t deadline) noexcept {
        const Status state = poll(now);
        if (state != Status::Ready)
            return {state == Status::Pending ? Status::Busy : state, {}};
        if (now >= deadline)
            return {Status::TimedOut, {}};
        if (!valid(rows, a) || !valid(rows, b))
            return {Status::InvalidInput, {}};
        if (sequence_ == UINT64_MAX) {
            disconnect();
            return {Status::Unavailable, {}};
        }
        for (size_t r = 0; r < rows; ++r) {
            const uint8_t *x = a.span.data + r * a.stride;
            const uint8_t *y = b.span.data + r * b.stride;
            for (size_t i = 0; i < kLanes; ++i) {
                int32_t sum = 0;
                for (size_t j = 4 * i; j < 4 * i + 4; ++j)
                    sum += signedByte(x[j]) * signedByte(y[j]);
                expected_[r][i] = static_cast<uint32_t>(sum);
            }
        }
        rows_ = rows;
        deadline_ = deadline;
        return {Status::Pending, {epoch_, ++sequence_}};
    }

    Status cancel(Ticket ticket, uint64_t now) noexcept {
        const Status state = check(ticket, now);
        return state == Status::Pending ? finish(Status::Cancelled) : state;
    }

    // Synchronous, one returned result only. No callbacks, waits or submissions.
    // A matching reply consumes the request even on errors. An unrelated reply
    // cannot consume a live request. Only Verified denotes numerical success.
    Status dispatch(const Returned &reply, uint64_t now) noexcept {
        const Status state = check(reply.ticket, now);
        if (state != Status::Pending)
            return state;
        switch (reply.outcome) {
        case Outcome::Unavailable:
        case Outcome::Crashed:
            disconnect();
            return reply.outcome == Outcome::Crashed ? Status::Crashed : Status::Unavailable;
        case Outcome::Failed:
            return finish(Status::Failed);
        case Outcome::Completed:
            break;
        default:
            return finish(Status::InvalidReply);
        }
        if (reply.rows != rows_ || !matches(reply.descriptor, hvx_) ||
            !valid(rows_, reply.output))
            return finish(Status::InvalidReply);
        for (size_t r = 0; r < rows_; ++r) {
            const uint8_t *p = reply.output.span.data + r * reply.output.stride;
            for (size_t i = 0; i < kLanes; ++i, p += 4) {
                const uint32_t actual = uint32_t(p[0]) | (uint32_t(p[1]) << 8) |
                                        (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
                if (actual != expected_[r][i])
                    return finish(Status::Mismatch);
            }
        }
        return finish(Status::Verified);
    }

private:
    static bool matches(Bytes d, bool hvx) noexcept {
        const auto v1 = dnk::describe(hvx);
        if (!d.data || d.size != sizeof(v1))
            return false;
        for (size_t i = 0; i < sizeof(v1); ++i)
            if (d.data[i] != v1.bytes[i])
                return false;
        return true;
    }

    static bool valid(size_t rows, Rows view) noexcept {
        return rows && rows <= kMaxRows && view.span.data && view.stride >= kTile &&
               view.stride <= PTRDIFF_MAX && (rows - 1) <= (PTRDIFF_MAX - kTile) / view.stride &&
               view.span.size == (rows - 1) * view.stride + kTile;
    }

    static int32_t signedByte(uint8_t x) noexcept {
        // Flip the sign bit to bias [-128, 127] into [0, 255], then unbias
        // in int32_t. This lets Clang fold the conversion into a signed load.
        return int32_t(x ^ 0x80u) - 128;
    }

    Status check(Ticket t, uint64_t now) noexcept {
        const Status state = poll(now);
        if (state == Status::Ready ||
            (state == Status::Pending && (t.epoch != epoch_ || t.sequence != sequence_)))
            return Status::Stale;
        return state;
    }

    Status finish(Status status) noexcept {
        rows_ = 0;
        deadline_ = 0;
        return status;
    }

    uint64_t epoch_;
    uint64_t sequence_ = 0;
    uint64_t last_ = 0;
    uint64_t deadline_ = 0;
    size_t rows_ = 0;
    bool online_ = false;
    bool hvx_ = false;
    uint32_t expected_[kMaxRows][kLanes]{};
};
} // namespace checked_dot
