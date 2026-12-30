// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

#include "CheckedDot.h"
#include "GaokunFastRpc.h"

// Host side only. No default transport, module, ordinal or device address.
namespace dot_session {
using checked_dot::Status;
using checked_dot::Ticket;
using checked_dot::Submission;

// A supported *host contract*, not a discovered SC8280XP RPC ABI. The backend
// must verify the exact export and its semantics independently of all replies.
enum class Profile : uint8_t { Unknown, PackedDot4V1 };
struct Proof {
    bool ordinarySession;
    bool ownedModule;
    Profile profile;
    gkcdsp::Method method; // packed A, B -> returned DNK4 descriptor, packed sums
    checked_dot::Evidence caps;
};
struct Call {
    Ticket ticket;
    uint64_t context;
};
enum class Event : uint8_t { Waiting, Reply, Lost, Crashed };
struct Receipt {
    Event event;
    Call call;
    gkcdsp::Bytes reply;
    // Independently confirmed bytes produced by this invocation. Never use
    // requested capacities as evidence of a write. Zero means unconfirmed.
    size_t descriptorBytes = 0;
    size_t sumsBytes = 0;
};

// Trusted, serialized, non-reentrant owner. attest binds the exact candidate
// and durably reserved epoch to an exclusive ordinary local application slot.
// Pin that binding through completion/drain. On revocation report loss.
// send copies the message synchronously. Only the caller-owned control storage
// may be retained. A matching canonical receipt implies synchronized final
// ownership transfer. Reply bytes remain stable through poll().
struct Backend {
    virtual bool attest(gkcdsp::Application, uint64_t epoch, Proof &) noexcept = 0;
    virtual bool send(Call, gkcdsp::Bytes message, gkcdsp::Buffer control) noexcept = 0;
    virtual Receipt receive(Call) noexcept = 0;
    virtual void stop(Call) noexcept = 0;
    virtual bool drained(Call) noexcept = 0; // all writers and callbacks retired
protected:
    ~Backend() = default;
};

class DotSession final {
public:
    DotSession(Backend &backend, gkcdsp::Application candidate, uint64_t previousEpoch) noexcept
        : backend_(backend), app_(candidate), rpc_(candidate), check_(previousEpoch) {}
    DotSession(const DotSession &) = delete;
    DotSession &operator=(const DotSession &) = delete;

    Status attach(uint64_t epoch, uint64_t now) noexcept {
        if (call_.context || method_.inputs) return Status::Busy;
        Proof p{};
        if (!backend_.attest(app_, epoch, p)) return Status::Unavailable;
        const auto &m = p.method;
        const auto n = m.lengths[0];
        if (!p.ordinarySession || !p.ownedModule || p.profile != Profile::PackedDot4V1 ||
            app_.client <= 1 || app_.module < 256 || app_.module == UINT32_MAX ||
            !app_.slot || app_.slot > 64 || m.number > 31 || m.inputs != 2 || m.outputs != 2 ||
            !n || n % kTile || n > checked_dot::kMaxRows * kTile || m.lengths[1] != n ||
            m.lengths[2] != sizeof(dnk::Descriptor) || m.lengths[3] != n)
            return Status::Unsupported;
        const auto s = check_.attach(&p.caps, epoch, now);
        if (s == Status::Ready) method_ = m;
        return s;
    }

    // control is exclusive until a matching terminal reply or drain() succeeds.
    // Inputs are borrowed just for this call. No caller-selected method or ABI.
    Submission begin(int32_t tid, checked_dot::Bytes a, checked_dot::Bytes b,
                     gkcdsp::Buffer control, uint64_t now, uint64_t deadline) noexcept {
        verified_ = false;
        if (draining()) return {Status::Busy, {}};
        auto sub = check_.begin(rows(), {a, kTile}, {b, kTile}, now, deadline);
        if (sub.status != Status::Pending) {
            if (sub.status == Status::TimedOut || sub.status == Status::ClockError ||
                sub.status == Status::Unavailable) expire(sub.status);
            return sub;
        }
        const gkcdsp::Bytes in[] = {{a.data, a.size}, {b.data, b.size}};
        if (gkcdsp::detail::overlaps(control.data, control.size, this, sizeof(*this))) {
            check_.cancel(sub.ticket, now);
            return {Status::InvalidInput, {}};
        }
        const auto s = rpc_.begin(tid, method_, in, 2, control);
        if (s != gkcdsp::Status::Ok) {
            check_.cancel(sub.ticket, now);
            if (s == gkcdsp::Status::Exhausted) {
                disconnect();
                return {Status::Unavailable, {}};
            }
            return {Status::InvalidInput, {}};
        }
        call_ = {sub.ticket, rpc_.pendingId()};
        const auto msg = rpc_.message();
        control.size = size_t(gkcdsp::detail::get(msg.data + 32, 8));
        if (!backend_.send(call_, msg, control)) {
            disconnect(); // even an ambiguous send failure requires drain
            return {Status::Unavailable, {}};
        }
        return sub;
    }

    Status poll(uint64_t now) noexcept {
        if (draining()) return Status::Busy;
        const auto s = check_.poll(now);
        if (s != Status::Pending) return expire(s);
        const auto r = backend_.receive(call_);
        if (r.event == Event::Waiting) return Status::Pending;
        if (r.call.context != call_.context || r.call.ticket.epoch != call_.ticket.epoch ||
            r.call.ticket.sequence != call_.ticket.sequence) return Status::Stale;
        if (r.event != Event::Reply) {
            disconnect();
            return r.event == Event::Crashed ? Status::Crashed : Status::Unavailable;
        }

        dnk::Descriptor descriptor{};
        const gkcdsp::Buffer out[] = {{descriptor.bytes, sizeof(descriptor)},
                                      {sums_, method_.lengths[3]}};
        // The codec checks allocated lengths. Only the backend can attest to
        // actual output coverage, including zero-valued tails. Give the codec
        // no copy destinations on short returns, but still check the envelope
        // so a malformed or unrelated packet cannot consume the live call.
        const bool full = r.descriptorBytes == sizeof(descriptor) &&
                          r.sumsBytes == method_.lengths[3];
        const auto completion = rpc_.finish(r.reply, full ? out : nullptr, full ? 2 : 0);
        if (rpc_.pendingId()) // unrelated or malformed, keep the original deadline
            return completion.status == gkcdsp::Status::Mismatch ? Status::Stale : Status::InvalidReply;
        const auto ticket = call_.ticket;
        call_ = {};
        if (!full || completion.status != gkcdsp::Status::Ok) {
            check_.cancel(ticket, now);
            return completion.status == gkcdsp::Status::RemoteError ? Status::Failed : Status::InvalidReply;
        }
        const auto verdict = check_.dispatch({ticket, checked_dot::Outcome::Completed,
            {descriptor.bytes, sizeof(descriptor)}, rows(), {{sums_, method_.lengths[3]}, kTile}}, now);
        verified_ = verdict == Status::Verified;
        return verdict;
    }

    Status cancel(Ticket ticket, uint64_t now) noexcept {
        if (draining()) return Status::Busy;
        return expire(check_.cancel(ticket, now));
    }
    void disconnect() noexcept {
        check_.disconnect();
        expire(Status::Unavailable);
    }
    // Stale and malformed packets need not consume the live invocation.
    // Never recycle the control storage while either predicate is true.
    bool pending() const noexcept { return rpc_.pendingId() != 0; }
    bool draining() const noexcept { return call_.context && !pending(); }
    bool drain() noexcept {
        if (!draining() || !backend_.drained(call_) || !rpc_.resetAfterDrain(call_.context))
            return false;
        call_ = {};
        return true;
    }
    // Read-only remote bytes until next begin() attempt or disconnect. Equality
    // is not evidence that a particular engine executed the operation.
    checked_dot::Bytes result() const noexcept {
        return verified_ ? checked_dot::Bytes{sums_, method_.lengths[3]} : checked_dot::Bytes{};
    }

private:
    static constexpr size_t kTile = checked_dot::kTile;
    size_t rows() const noexcept { return method_.lengths[0] / kTile; }
    Status expire(Status s) noexcept {
        // Already detached. A stopped call may still be awaiting drain(),
        // but repeated offline polls and disconnects have no work here.
        if (!method_.inputs) return s;
        if (s == Status::Unavailable || s == Status::ClockError) {
            method_ = {};
            verified_ = false;
        }
        if ((s == Status::Cancelled || s == Status::TimedOut || s == Status::Unavailable ||
             s == Status::ClockError) && rpc_.cancel(call_.context)) backend_.stop(call_);
        return s;
    }

    Backend &backend_;
    const gkcdsp::Application app_;
    gkcdsp::FastRpc rpc_;
    checked_dot::Dispatcher check_;
    gkcdsp::Method method_{};
    Call call_{};
    bool verified_ = false;
    uint8_t sums_[checked_dot::kMaxRows * kTile]{};
};
} // namespace dot_session
