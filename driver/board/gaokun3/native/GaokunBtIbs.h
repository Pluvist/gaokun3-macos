// SPDX-License-Identifier: BSD-2-Clause-Patent
// Single-owner H4 byte stream after confirmed QCA IBS setup. Never use during
// bootstrap, suspend, or recovery. No clock votes or OS registration here.
#pragma once
#include "GaokunBtQca.h"

namespace gaokun::bt {

// TX uses the GENI synchronous writeBytes contract: success means drained,
// failure may have put a prefix on the wire. Never replay an ambiguous write.
// Clock::nowMs() returns monotonic milliseconds, including time spent in TX.
template <typename Uart, typename Clock>
class Wcn6855IbsLink {
public:
    enum class Rx { Idle, Progress, NeedSpace, Failed };
    enum class Tx { Idle, Waiting, Sent, Invalid, Failed };

    Wcn6855IbsLink(Uart &uart, Clock &clock) : uart_(uart), clock_(clock) {}
    const IbsController &ibs() const { return ibs_; }

    // Drain one bounded snapshot, preserving any suffix the HCI consumer
    // cannot accept. Use count even on NeedSpace and resume when room returns.
    // Progress can mean IBS alone. On Failed reset the link.
    Rx receive(uint8_t *out, size_t capacity, size_t &count) {
        return receiveImpl<false>(out, capacity, count);
    }

    // Alternative to receive() for consumers of exact H4 packets. Start
    // with used=0. Retain the entire prefix across Progress/Idle/NeedSpace.
    // Only a packet type publishes bytes (including the H4 indicator).
    // Hold them until accepted, then zero used. Never mix RX APIs. A short
    // buffer can be enlarged by copying the prefix before retrying.
    // While waking, used=capacity=0 can service leading IBS controls on RX
    // readiness. Each Progress covers at most one snapshot. Service pending
    // RX before a due retry, even if no packet storage is available.
    enum class PacketRx { Idle, Progress, NeedSpace, Invalid, Failed, Event, Acl, Sco, Iso };
    PacketRx receivePacket(uint8_t *out, size_t capacity, size_t &used) {
        if (failed_) { used = 0; return PacketRx::Failed; }
        const size_t prefix = body_ ? gk_bt_h4_frame_size(header_, sizeof(header_)) - body_
                                    : headerBytes_;
        if (used != prefix || used > capacity || (!out && capacity)) return PacketRx::Invalid;
        const size_t header = body_ ? gk_bt_h4_header_size(header_[0]) : headerBytes_;
        for (size_t i = 0; i < header; ++i)
            if (out[i] != header_[i]) return PacketRx::Invalid;
        if (used == capacity) {
            // Never skip a held H4 prefix to look for an ACK.
            if (used || ibs_.txState != IbsState::Waking) return PacketRx::NeedSpace;
            size_t ignored;
            const Rx result = receiveImpl<true>(nullptr, 0, ignored);
            if (result == Rx::Failed) return PacketRx::Failed;
            // An ACK can be followed by a blocked H4 indicator in this batch.
            if (ibs_.txState == IbsState::Awake || result == Rx::Progress)
                return PacketRx::Progress;
            return PacketRx::NeedSpace;
        }

        size_t count;
        const Rx result = receiveImpl<true>(out + used, capacity - used, count);
        if (result == Rx::Failed) { used = 0; return PacketRx::Failed; }
        used += count;
        if (headerBytes_ || body_ || !used) {
            if (used == capacity || result == Rx::NeedSpace) return PacketRx::NeedSpace;
            return result == Rx::Idle ? PacketRx::Idle : PacketRx::Progress;
        }
        switch (out[0]) {
        case GK_BT_H4_EVENT: return PacketRx::Event;
        case GK_BT_H4_ACL: return PacketRx::Acl;
        case GK_BT_H4_SCO: return PacketRx::Sco;
        case GK_BT_H4_ISO: return PacketRx::Iso;
        default: close(); used = 0; return PacketRx::Failed;
        }
    }

    // Serialized channel close is terminal. Discard caller-owned RX and
    // TX storage too. A new session requires a fresh link and clean UART.
    void close() { failed_ = true; }

private:
    template <bool OnePacket>
    Rx receiveImpl(uint8_t *out, size_t capacity, size_t &count) {
        count = 0;
        if (failed_) return Rx::Failed;
        if (!out) capacity = 0;
        auto fail = [&] {
            count = 0;
            failed_ = true;
            return Rx::Failed;
        };
        if (pos_ == end_) {
            pos_ = 0;
            if (!uart_.readAvailable(input_, sizeof(input_), end_)) return fail();
            if (!end_) return Rx::Idle;
        }
        while (pos_ != end_) {
            const uint8_t b = input_[pos_];
            if (!headerBytes_ && !body_) {
                if (b == kIbsWakeInd || b == kIbsWakeAck || b == kIbsSleepInd) {
                    const auto before = ibs_.txState;
                    const uint8_t reply = ibs_.onRxByte(b);
                    if (reply && !uart_.writeBytes(&reply, 1)) return fail();
                    if (before == IbsState::Waking && ibs_.txState == IbsState::Awake)
                        lastTx_ = clock_.nowMs();
                    ++pos_;
                    continue;
                }
                // Drain adjacent IBS controls before the consumer can stall.
                // Leave the next H4 indicator in this snapshot.
                if (OnePacket && count) break;
                if (b == kH4Command || !gk_bt_h4_header_size(b)) return fail();
            }
            if (count == capacity) return Rx::NeedSpace;
            if (body_) {
                --body_;
            } else {
                header_[headerBytes_++] = b;
                if (headerBytes_ == gk_bt_h4_header_size(header_[0])) {
                    body_ = gk_bt_h4_frame_size(header_, headerBytes_) - headerBytes_;
                    headerBytes_ = 0;
                }
            }
            out[count++] = b;
            ++pos_;
        }
        return Rx::Progress;
    }

public:

    // Caller keeps the entire packet queued until Sent. Pass nullptr, 0
    // when the queue is empty. Service pending RX first, retry after RX
    // progress or a deadline. Discard this instance on channel close.
    Tx transmit(const uint8_t *frame, size_t n) {
        if (failed_) return Tx::Failed;
        if ((!n && frame) || (n && (!frame || frame[0] == kH4Event ||
                                   gk_bt_h4_frame_size(frame, n) != n)))
            return Tx::Invalid;
        if (ibs_.txState == IbsState::Waking) {
            if (delayMs()) return Tx::Waiting;
            if (attempts_ == kMaxAttempts) return failTx();
            return wake();
        }
        if (n) {
            if (ibs_.txState == IbsState::Asleep) {
                // A pre-wake snapshot can contain an old ACK behind blocked
                // H4 bytes. Consume that snapshot before arming a new wake.
                if (pos_ != end_) return Tx::Waiting;
                attempts_ = 0;
                return wake();
            }
            if (!uart_.writeBytes(frame, n)) return failTx();
            lastTx_ = clock_.nowMs();
            return Tx::Sent;
        }
        if (ibs_.txState == IbsState::Awake && !delayMs()) {
            if (!uart_.writeBytes(&kIbsSleepInd, 1)) return failTx();
            ibs_.enterTxSleep();
        }
        return Tx::Idle;
    }

    // A host byte queue may split or combine H4 packets. Supply its
    // contiguous prefix and total storage capacity. Keep that prefix stable
    // across Waiting. Only Sent releases bytes, one complete frame at a time.
    // Idle with a short prefix needs more input. Continue servicing deadlines.
    // Invalid (including a frame larger than storage) requires caller action.
    // On Failed discard the session and queue, never replay a possible prefix.
    Tx transmitQueued(const uint8_t *bytes, size_t used, size_t capacity, size_t &consumed) {
        consumed = 0;
        if (failed_) return Tx::Failed;
        if (used > capacity || (used && !bytes)) return Tx::Invalid;
        if (!used) return transmit(nullptr, 0);
        const size_t header = gk_bt_h4_header_size(bytes[0]);
        if (!header || bytes[0] == kH4Event || header > capacity) return Tx::Invalid;
        const size_t n = gk_bt_h4_frame_size(bytes, used);
        if (n > capacity) return Tx::Invalid;
        if (!n || n > used) return transmit(nullptr, 0);
        const Tx result = transmit(bytes, n);
        if (result == Tx::Sent) consumed = n;
        return result;
    }

    // No periodic idle poll. Service RX on input or consumer readiness.
    // A due TX deadline requires transmit(), with the actual host queue.
    uint32_t delayMs() const {
        if (failed_ || ibs_.txState == IbsState::Asleep) return UINT32_MAX;
        const uint32_t limit = ibs_.txState == IbsState::Waking ? kRetryMs : kIdleMs;
        const uint64_t elapsed = clock_.nowMs() - lastTx_;
        return elapsed >= limit ? 0 : limit - uint32_t(elapsed);
    }

private:
    // Linux hci_qca.c host idle and wake retransmission defaults. Bound
    // unanswered requests following QcaBluetooth qbt_step.
    static constexpr uint32_t kRetryMs = 100, kIdleMs = 2000, kMaxAttempts = 10;
    Tx wake() {
        if (!uart_.writeBytes(&kIbsWakeInd, 1)) return failTx();
        if (!attempts_) ibs_.prepareTx();
        else ++ibs_.wakeIndsSent;
        ++attempts_;
        lastTx_ = clock_.nowMs();
        return Tx::Waiting;
    }
    Tx failTx() { failed_ = true; return Tx::Failed; }

    Uart &uart_;
    Clock &clock_;
    IbsController ibs_{IbsState::Asleep, IbsState::Asleep};
    uint64_t lastTx_ = 0;
    size_t pos_ = 0, end_ = 0, body_ = 0;
    uint8_t input_[64]{}; // software batch limit, independent of hardware depth
    uint8_t header_[5]{};
    uint8_t headerBytes_ = 0, attempts_ = 0;
    bool failed_ = false;
};

} // namespace gaokun::bt
