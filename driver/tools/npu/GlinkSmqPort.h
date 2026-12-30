// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "SmqChannel.h"
#include "QcomGlink.h"

namespace dot_session {

// Inclusive upper 48-bit SMQ sequence range, durably reserved BEFORE use.
// Never reissue any part of an old producer's range, even after a crash.
// All slots in one process share an allocator and can share its reservation.
struct SequenceRange { uint64_t first, last; };

// The platform owner must independently authorize THIS initialized link, its
// exclusive ordinary application and a durable epoch. All binding storage is
// stable for the registration lifetime. Revocation is permanent for that epoch.
// SMQ replies carry no local epoch, so the sequence range is mandatory too.
struct GlinkResources {
    virtual bool authorize(const QcomGlink &, Binding &, SequenceRange &) noexcept = 0;
    virtual bool current(const QcomGlink &, uint64_t epoch) noexcept = 0;
    // Pin the exact image, still CPU-owned. publish synchronizes it once,
    // after relocation and before the first attempt to send the envelope.
    virtual gkcdsp::Mapping pin(Call, gkcdsp::Buffer) noexcept = 0;
    virtual bool publish(Call) noexcept = 0;
    // As for SmqPort, retire must synchronize all writes, transfer ownership
    // and report independently established output coverage (unknown = zero).
    virtual bool retire(Call, Coverage &) noexcept = 0;
    // Every pin attempt, even a failed one, requires retirement or cancel
    // followed by quiet. GLINK intent return is never a DMA fence.
    virtual void cancel(Call) noexcept = 0;
    // No TX_DATA for this call entered the FIFO. The owner can undo local
    // mapping / publish work without waiting for a nonexistent peer reply.
    // Keep the same quiet() requirement, including CPU synchronization.
    virtual void cancelUnsent(Call call) noexcept { cancel(call); }
    virtual bool quiet(Call) noexcept = 0;
protected:
    ~GlinkResources() = default;
};

// One registration, one DotSession. The existing link owner serializes
// qcom_glink_poll and session operations, including kicks (no reentry).
// QcomGlink retains callback/context and RX storage until link teardown.
// Keep this object alive until polling has stopped and the link is retired.
class GlinkSmqPort final : private SmqPort {
public:
    GlinkSmqPort(QcomGlink &link, GlinkResources &owner) noexcept
        : link_(link), owner_(owner), channel_(this) {}
    GlinkSmqPort(const GlinkSmqPort &) = delete;
    GlinkSmqPort &operator=(const GlinkSmqPort &) = delete;

    // Register only on an authorized, dedicated edge. Never replace another
    // consumer or initialize/reset the underlying FIFOs. OPEN is asynchronous.
    bool registerChannel() noexcept {
        static_assert(sizeof(Binding::service) <= QCOM_GLINK_NAME);
        Binding b{};
        SequenceRange range{};
        if (endpoint_ || link_.broken || !owner_.authorize(link_, b, range) ||
            !b.ordinaryCdsp() || !b.epoch || !b.proof.caps.local ||
            !b.proof.caps.applicationCdsp || b.app.client <= 1 || b.app.module < 256 ||
            b.app.module == UINT32_MAX || !b.app.slot || b.app.slot > 64 ||
            !owner_.current(link_, b.epoch)) return false;
        bool freeSlot = false;
        for (const auto &c : link_.channel) {
            if (c.used && Binding::label(c.name, Binding::service)) return false;
            if (!c.used) freeSlot = true;
        }
        if (!freeSlot || !gkcdsp::detail::sequences.resume(range.first, range.last)) return false;
        const QcomGlinkClient client{state, receive};
        endpoint_ = qcom_glink_channel(&link_, Binding::service, kIntentBytes, kDepth,
                                       storage_, &client, this, 1);
        if (!endpoint_) return false;
        binding_ = b;
        range_ = range;
        return true;
    }

    SmqChannel &channel() noexcept { return channel_; }

private:
    static constexpr unsigned kDepth = 4, kIntentBytes = 64;
    struct Packet {
        Call source;
        uint32_t bytes;
        uint8_t data[16];
    };
    enum class Phase { Idle, Pinned, Queued, Sent, Stopping };
    enum class Wait : uint8_t { None, Read, Offer, Reuse };

    static void state(void *ctx, QcomGlinkChannel *c, int up) noexcept {
        auto &p = *static_cast<GlinkSmqPort *>(ctx);
        // Even CLOSE followed by OPEN within one poll invalidates this lease.
        if (c != p.endpoint_ || !up) p.lost_ = true;
    }
    static void receive(void *ctx, QcomGlinkChannel *c, const uint8_t *data,
                        uint32_t bytes) noexcept {
        auto &p = *static_cast<GlinkSmqPort *>(ctx);
        if (p.phase_ != Phase::Sent || p.lost_) return;
        if (c != p.endpoint_ || p.count_ == kDepth || (!data && bytes)) {
            p.lost_ = true;
            return;
        }
        // GLINK immediately reuses the intent after the callback. Preserve
        // the full length even when the copied prefix resembles a valid reply.
        auto &r = p.rx_[(p.head_ + p.count_) % kDepth];
        r.source = p.live_;
        r.bytes = bytes;
        for (size_t i = 0; i < bytes && i < sizeof(r.data); ++i) r.data[i] = data[i];
        ++p.count_;
    }

    bool ready() noexcept {
        return endpoint_ && !lost_ && !link_.broken && endpoint_->up &&
               endpoint_->context == this && owner_.current(link_, binding_.epoch);
    }
    bool confirm(gkcdsp::Application, uint64_t, Binding &out) noexcept override {
        // Only new sessions need another sequence. A queued or sent call
        // remains valid after this or another slot consumes the last ID.
        if (gkcdsp::detail::sequences.past(range_.last) || !ready()) return false;
        out = binding_; // SmqChannel checks exact candidate and epoch.
        return true;
    }
    gkcdsp::Mapping pin(Call call, gkcdsp::Buffer image) noexcept override {
        const auto seq = call.context >> 16;
        if (seq < range_.first || seq > range_.last || !ready()) return {};
        live_ = call;
        phase_ = Phase::Pinned;
        return owner_.pin(call, image);
    }
    bool attempt() noexcept {
        if ((phase_ != Phase::Pinned && phase_ != Phase::Queued) || !ready()) return false;
        // An INTENT offer or a refusal clears intent_asked in QcomGlink.
        // Until then, only a reusable outstanding intent can enable TX.
        if (wait_ == Wait::Offer && endpoint_->intent_asked) return true;
        // The peer may read only as many bytes as our last READ_NOTIF
        // occupied. Retrying then would consume every byte it frees. While
        // the producer is unchanged, wait for a net gain in usable space.
        if (wait_ == Wait::Read && *link_.tx.head == blockedHead_ &&
            qcom_glink_tx_avail(&link_.tx) <= blockedRoom_)
            return true;
        // QcomGlink stamps no arrival time on its complete-message callback.
        // Delay publication and TX while the link owner consumes pre-TX traffic
        // (including CLOSE) and completes any partial message on this channel.
        // Otherwise a later callback would inherit the new call's identity.
        // Also preserve progress()'s priority for deferred ACKs and intent
        // returns on the shared FIFO. Only qcom_glink_poll services them.
        if (link_.reply_due) return true;
        for (const auto &ch : link_.channel) {
            if (!ch.used) continue;
            for (unsigned i = 0; i < ch.intent_count; ++i) {
                const auto &intent = ch.local[i];
                if (intent.done_due || (&ch == endpoint_ && intent.fill)) return true;
            }
        }
        if (qcom_glink_rx_avail(&link_.rx)) return true;
        if (phase_ == Phase::Pinned) {
            if (!owner_.publish(live_)) return false;
            phase_ = Phase::Queued;
            // Synchronizing the image may take time. Recheck the lease and
            // the remote producer's head before committing the envelope.
            if (!ready()) return false;
            if (qcom_glink_rx_avail(&link_.rx)) return true;
        }
        // Sample before send so a concurrent read enables a retry. Only a
        // FIFO space failure increments tx_blocked, even if no notification
        // fits. A request for an intent is a separate wait condition.
        const auto room = qcom_glink_tx_avail(&link_.tx);
        const auto blocked = link_.tx_blocked;
        const bool asked = endpoint_->intent_asked;
        const int rc = qcom_glink_send(&link_, endpoint_, tx_, sizeof(tx_));
        if (rc == QcomGlinkAgain && link_.tx_blocked != blocked) {
            wait_ = Wait::Read;
            blockedRoom_ = room;
            blockedHead_ = *link_.tx.head;
        } else if (rc == QcomGlinkAgain && endpoint_->intent_asked) {
            // A cancelled call can leave a channel request outstanding.
            // Check once per wait for busy slots that RX_DONE_W_REUSE
            // could release without clearing intent_asked.
            if (!asked || wait_ != Wait::Reuse) {
                wait_ = Wait::Offer;
                for (const auto &slot : endpoint_->remote)
                    if (slot.valid && slot.busy && slot.size >= sizeof(tx_)) {
                        wait_ = Wait::Reuse;
                        break;
                    }
            }
        } else {
            wait_ = Wait::None;
        }
        if (rc == QcomGlinkOk) phase_ = Phase::Sent;
        return rc == QcomGlinkOk || rc == QcomGlinkAgain;
    }
    bool write(gkcdsp::Bytes data) noexcept override {
        if (phase_ != Phase::Pinned || data.size != sizeof(tx_)) return false;
        for (size_t i = 0; i < sizeof(tx_); ++i) tx_[i] = data.data[i];
        return attempt();
    }
    Read read(gkcdsp::Buffer dst) noexcept override {
        // Retry only on session poll, AFTER DotSession checks its deadline.
        // A doorbell, callback or link poll alone must never trigger a retry.
        if (phase_ == Phase::Sent ? !ready() : !attempt())
            return {ReadState::Closed, live_, 0, 0};
        if (!count_) return {};
        const auto &r = rx_[head_];
        head_ = (head_ + 1) % kDepth;
        --count_;
        size_t n = 0;
        while (n < r.bytes && n < sizeof(r.data) && n < dst.size) {
            dst.data[n] = r.data[n];
            ++n;
        }
        return {ReadState::Datagram, r.source, r.bytes, n};
    }
    void clear() noexcept {
        phase_ = Phase::Idle;
        wait_ = Wait::None;
        live_ = {};
        head_ = count_ = 0;
    }
    bool retire(Call call, Coverage &w) noexcept override {
        if (phase_ != Phase::Sent || !ready() || !owner_.retire(call, w)) return false;
        clear();
        return true;
    }
    void cancel(Call call) noexcept override {
        if (phase_ == Phase::Idle) return; // lost before owner_.pin
        const bool unsent = phase_ == Phase::Pinned || phase_ == Phase::Queued;
        phase_ = Phase::Stopping;
        if (unsent) owner_.cancelUnsent(call);
        else owner_.cancel(call);
    }
    bool quiet(Call call) noexcept override {
        if (phase_ == Phase::Idle) return true;
        if (phase_ != Phase::Stopping || !owner_.quiet(call)) return false;
        clear();
        return true;
    }

    QcomGlink &link_;
    GlinkResources &owner_;
    SmqChannel channel_;
    QcomGlinkChannel *endpoint_ = nullptr;
    Binding binding_{};
    SequenceRange range_{};
    Call live_{};
    Phase phase_ = Phase::Idle;
    Wait wait_ = Wait::None;
    uint32_t blockedRoom_ = 0, blockedHead_ = 0;
    bool lost_ = false;
    unsigned head_ = 0, count_ = 0;
    Packet rx_[kDepth]{};
    uint8_t storage_[kDepth * kIntentBytes]{}, tx_[gkcdsp::kMessageBytes]{};
};
} // namespace dot_session
