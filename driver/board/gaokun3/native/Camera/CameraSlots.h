// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace gkcam::slots {

// GaokunCamAbi.h v1 producer prefix. Values only, never overlay a mapping.
// Userland telemetry begins at byte 104 and is outside this contract.
inline constexpr uint32_t kMagic = 0x4743414dU, kVersion = 1, kSlotBytes = 0x400000;
inline constexpr uint32_t kFront = 1, kRear = 2;
struct Control {
    uint32_t magic, version, availMask, state, activeCam;
    uint32_t width, height, lineBytes, stride, frameBytes, bayerOrder, rotate180;
    uint32_t reserved0;
    uint64_t frameSeq, frameTimestampNs;
    uint32_t frameSlot, expLines, againVal, meanLuma, pkts, ecc, crc;
    int32_t kernelErr;
};
static_assert(offsetof(Control, frameSeq) == 56 && offsetof(Control, frameSlot) == 72 &&
              offsetof(Control, kernelErr) == 100 && sizeof(Control) == 104);

// GaokunCamera.cpp startUserlandStream: only these two RAW10 modes.
inline constexpr bool validLayout(const Control &c) {
    const bool rear = c.activeCam == kRear;
    const uint32_t width = rear ? 2104 : 1632, height = rear ? 1560 : 1224;
    const uint32_t line = width / 4 * 5, stride = (line + 15U) & ~15U;
    return (rear || c.activeCam == kFront) && c.magic == kMagic && c.version == kVersion &&
           !c.reserved0 && c.frameSlot < 2 && c.width == width && c.height == height &&
           c.lineBytes == line && c.stride == stride && c.frameBytes == stride * height &&
           c.frameBytes <= kSlotBytes && c.bayerOrder == uint32_t(rear) &&
           c.rotate180 == uint32_t(rear);
}

// Ignore implicit padding, never compare object representations.
inline constexpr bool samePublication(const Control &a, const Control &b) {
    return a.magic == b.magic && a.version == b.version && a.availMask == b.availMask &&
           a.state == b.state && a.activeCam == b.activeCam && a.width == b.width &&
           a.height == b.height && a.lineBytes == b.lineBytes && a.stride == b.stride &&
           a.frameBytes == b.frameBytes && a.bayerOrder == b.bayerOrder &&
           a.rotate180 == b.rotate180 && a.reserved0 == b.reserved0 &&
           a.frameSeq == b.frameSeq && a.frameTimestampNs == b.frameTimestampNs &&
           a.frameSlot == b.frameSlot && a.expLines == b.expLines && a.againVal == b.againVal &&
           a.meanLuma == b.meanLuma && a.pkts == b.pkts && a.ecc == b.ecc &&
           a.crc == b.crc && a.kernelErr == b.kernelErr;
}

// External facts. This validator cannot grant access, reserve a route or light an LED.
struct Access {
    uint64_t generation, lease;
    uint32_t camera; // ABI activeCam, not an Android camera index
    bool authorized, exclusive, ledLit;
};

struct Sample {
    Access access;
    uint64_t observedNs; // producer uptime clock
    Control page;        // already stable, acquired on this side of the copy
};

struct RawCopy {
    const uint8_t *data;
    size_t bytes; // exact private frame extent including line padding
};

// Trusted producer/adapter receipt for this exact publication and destination.
// The producer must inhibit reuse from before sampling through the entire copy,
// complete DMA and synchronize the bytes for CPU access BEFORE copying.
// The privacy/ownership interlock must span both samples and the handoff.
// v1 supplies no such receipt. Never derive these facts from equal frameSeq.
struct Receipt {
    uint64_t generation, lease;
    Control published;
    RawCopy destination;
    bool heldThroughCopy, dmaComplete, cpuSynchronized, interlocked;
};

enum class Status : uint8_t {
    Closed, WrongGeneration, Revoked, Inactive, Layout, Changed, Unconfirmed,
    BadCopy, Sequence, Timestamp, WrongSlot, Accepted
};

struct Result {
    Status status;
    uint64_t missed = 0; // intervening producer publications on acceptance only
};

// One noncopyable validator per serialized shared route, kept across switches.
// The owner must stop on revocation, sleep, disconnect or any stream transition,
// including transitions between calls. No asynchronous delivery right is returned.
class CameraSlots {
    Access owner_{};
    uint64_t base_ = 0, lastSeq_ = 0, lastTime_ = 0, observed_ = 0;
    bool live_ = false;

    static bool allowed(const Access &a) {
        return a.generation && a.lease && (a.camera == kFront || a.camera == kRear) &&
               a.authorized && a.exclusive && a.ledLit;
    }

    bool owned(const Access &a) const {
        return allowed(a) && a.lease == owner_.lease && a.camera == owner_.camera;
    }

    bool active(const Control &c) const {
        return !c.kernelErr && c.activeCam == owner_.camera && c.state == owner_.camera &&
               (c.availMask & owner_.camera) && !(c.availMask & ~(kFront | kRear));
    }

    Result close(Status reason) {
        live_ = false;
        return {reason};
    }

public:
    CameraSlots() = default;
    CameraSlots(const CameraSlots &) = delete;
    CameraSlots &operator=(const CameraSlots &) = delete;

    // Trusted boundary after quiescing the prior producer, before the first arm.
    // Switching resets curSlot to zero but does not clear frameSeq or timestamp.
    bool begin(const Access &a, uint64_t priorSeq, uint64_t startNs) {
        if (live_ || !allowed(a) || a.generation <= owner_.generation ||
            priorSeq < lastSeq_ || priorSeq == UINT64_MAX || !startNs ||
            startNs < observed_ || startNs == UINT64_MAX) return false;
        owner_ = a;
        base_ = lastSeq_ = priorSeq;
        observed_ = lastTime_ = startNs;
        live_ = true;
        return true;
    }

    bool live() const { return live_; }

    void stop(uint64_t generation) {
        if (generation == owner_.generation) live_ = false;
    }

    // Neither reads pixels nor retains the private buffer. Only Accepted advances
    // the frame cursor. A rejected frame forms part of the next sequence gap.
    [[nodiscard]] Result check(const Sample &before, const Sample &after,
                               RawCopy copy, const Receipt *proof) {
        if (!live_) return {Status::Closed};
        if (before.access.generation != owner_.generation ||
            after.access.generation != owner_.generation) {
            if (before.access.generation == after.access.generation &&
                before.access.generation < owner_.generation) return {Status::WrongGeneration};
            return close(Status::WrongGeneration);
        }
        if (!owned(before.access) || !owned(after.access)) return close(Status::Revoked);
        // Do not hide loss of the current interlock behind a malformed frame.
        if (proof && proof->generation == owner_.generation && proof->lease == owner_.lease &&
            !proof->interlocked) return close(Status::Revoked);
        const Control &c = before.page;
        if (!active(c) || !active(after.page)) return close(Status::Inactive);
        if (!validLayout(c) || !validLayout(after.page)) return {Status::Layout};
        if (!samePublication(c, after.page)) return {Status::Changed};
        if (!proof || !proof->heldThroughCopy || !proof->dmaComplete ||
            !proof->cpuSynchronized || proof->generation != owner_.generation ||
            proof->lease != owner_.lease || !samePublication(c, proof->published))
            return {Status::Unconfirmed};
        if (!copy.data || copy.bytes != c.frameBytes || copy.data != proof->destination.data ||
            copy.bytes != proof->destination.bytes ||
            reinterpret_cast<uintptr_t>(copy.data) > UINTPTR_MAX - (copy.bytes - 1))
            return {Status::BadCopy};
        if (c.frameSeq <= lastSeq_) return {Status::Sequence};
        if (c.frameTimestampNs <= lastTime_ || c.frameTimestampNs > before.observedNs ||
            before.observedNs < observed_ || after.observedNs < before.observedNs)
            return {Status::Timestamp};
        if (c.frameSlot != ((c.frameSeq - base_ - 1) & 1U)) return {Status::WrongSlot};
        const uint64_t missed = c.frameSeq - lastSeq_ - 1;
        lastSeq_ = c.frameSeq;
        lastTime_ = c.frameTimestampNs;
        observed_ = after.observedNs;
        return {Status::Accepted, missed};
    }
};

} // namespace gkcam::slots
