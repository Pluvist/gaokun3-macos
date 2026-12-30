// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

#include "CameraSlots.h"

namespace gkcam::slots {

// In-process contracts for a trusted adapter, never a wire ABI or a control
// page overlay. Save the ticket by value BEFORE submission. Never reconstruct
// it from the selected camera, current slot or publication at callback time.
struct SlotTicket {
    uint64_t generation, lease, sequence;
    uint32_t camera, slot, bytes; // bytes is the canonical GCAM publication/copy extent
};

struct SlotBoundary {
    Access access;
    uint64_t priorSeq, startNs;
};

enum class RouteFact : uint8_t { Started, Quiesced, Drained };
enum class SlotFact : uint8_t { DmaComplete, CpuSynchronized, Hold, Interlocked, Release };

// All callbacks are synchronous, nonthrowing, and fail closed on uncertainty.
// Started confirms this exact boundary before the first submission, including
// the live privacy/ownership interlock. Quiesced confirms all writers stopped.
// Drained additionally retires every submission, callback, pin and mapping
// reference, even after a partial operation. A pending fact returns false.
//
// DmaComplete and CpuSynchronized require independent producer evidence for
// the ticket's actual source range in that order. A repacking adapter binds
// the source plane separately from the copy extent. Hold excludes reuse and
// acquires the session interlock before sampling. Interlocked confirms continued ownership
// and a valid pin, both locked through handoff. Release is requested exactly
// once per successful Hold, even on cancellation. Resolve a pending release
// or lost acknowledgement during Drained, without a second return.
// Loss of authority at any time must also call stop immediately.
// sample acquires stable metadata and fresh access under the hold. copy makes
// an isolated private copy of exactly this ticket, valid through Release.
// Never implement a fact via v1 metadata, a retained descriptor or a fence.
struct SlotOwnerOps {
    void *context;
    bool (*route)(void *, const SlotBoundary &, RouteFact);
    bool (*confirm)(void *, const SlotTicket &, SlotFact);
    bool (*sample)(void *, const SlotTicket &, Sample &);
    RawCopy (*copy)(void *, const SlotTicket &);
};

// Invoke CameraSlots::check inside this callback. All arguments expire on
// return. Commit synchronously under the same interlock or return false.
using SlotSink = bool (*)(void *, const Sample &, const Sample &, RawCopy, const Receipt &);

// One long-lived instance per serialized route. Every writer must reserve
// before using a slot. Only stop/disconnect may mutate state from callbacks.
// Queue other asynchronous events on the same loop. Keep the adapter and
// buffers alive until drain succeeds. No hardware or mapping access here.
class CameraSlotOwner {
    enum class Phase : uint8_t { Idle, Starting, Live, Stopping, Draining };
    enum class Stage : uint8_t { Free, Writing, Completed, Synced, Published, Held };
    struct Cell {
        Stage stage;
        SlotTicket key;
        Receipt proof;
    };
    SlotOwnerOps ops_;
    SlotBoundary boundary_{};
    Cell cells_[2]{};
    uint64_t issued_ = 0, published_ = 0, timestamp_ = 0, observed_ = 0;
    Phase phase_ = Phase::Idle;
    bool busy_ = false, connected_ = false;

    static bool allowed(const Access &a) {
        return a.generation && a.lease && (a.camera == kFront || a.camera == kRear) &&
               a.authorized && a.exclusive && a.ledLit;
    }

    Cell *find(const SlotTicket &t, Stage stage) {
        if (busy_ || !live() || t.slot > 1) return nullptr;
        auto &c = cells_[t.slot];
        const auto &k = c.key;
        return c.stage == stage && t.generation == k.generation && t.lease == k.lease &&
               t.sequence == k.sequence && t.camera == k.camera && t.slot == k.slot &&
               t.bytes == k.bytes ? &c : nullptr;
    }

    bool advance(SlotTicket t, Stage from, Stage to, SlotFact fact) {
        auto *c = find(t, from);
        if (!c) return false;
        busy_ = true;
        const bool ok = ops_.confirm(ops_.context, c->key, fact) && live();
        if (ok) {
            c->stage = to;
            if (fact == SlotFact::DmaComplete) c->proof.dmaComplete = true;
            else c->proof.cpuSynchronized = true;
        }
        busy_ = false;
        return ok;
    }

    bool sample(const Cell &c, Sample &out) {
        if (!ops_.sample(ops_.context, c.key, out) || !live()) return false;
        const auto &a = out.access;
        if (!allowed(a) || a.generation != c.key.generation || a.lease != c.key.lease ||
            a.camera != c.key.camera || !samePublication(out.page, c.proof.published) ||
            out.observedNs < out.page.frameTimestampNs || out.observedNs < observed_)
            return false;
        observed_ = out.observedNs;
        return true;
    }

    bool capture(Cell &c, Sample &before, Sample &after) {
        if (!sample(c, before)) return false;
        const auto copy = ops_.copy(ops_.context, c.key);
        if (!live() || !copy.data || copy.bytes != c.key.bytes ||
            reinterpret_cast<uintptr_t>(copy.data) > UINTPTR_MAX - (copy.bytes - 1) ||
            !sample(c, after)) return false;
        auto &p = c.proof;
        p.destination = copy;
        p.interlocked = ops_.confirm(ops_.context, c.key, SlotFact::Interlocked) && live();
        p.heldThroughCopy = p.interlocked && c.stage == Stage::Held;
        return p.heldThroughCopy;
    }

public:
    explicit CameraSlotOwner(SlotOwnerOps ops) : ops_(ops) {}
    CameraSlotOwner(const CameraSlotOwner &) = delete;
    CameraSlotOwner &operator=(const CameraSlotOwner &) = delete;

    bool live() const { return phase_ == Phase::Live; }
    uint64_t id() const { return phase_ == Phase::Idle ? 0 : boundary_.access.generation; }
    void setConnected(bool value) {
        connected_ = value;
        if (!value) stop(id());
    }

    // A rejected Started callback still consumes the generation and requires
    // cleanup. On false, drain a nonzero id() before another attempt.
    bool begin(SlotBoundary b) {
        if (busy_ || id() || !connected_ || !allowed(b.access) ||
            b.access.generation <= boundary_.access.generation || b.priorSeq < published_ ||
            b.priorSeq == UINT64_MAX || !b.startNs || b.startNs == UINT64_MAX ||
            b.startNs < observed_ || b.startNs < timestamp_ ||
            !ops_.route || !ops_.confirm || !ops_.sample || !ops_.copy) return false;
        boundary_ = b;
        phase_ = Phase::Starting;
        busy_ = true;
        const bool started = ops_.route(ops_.context, boundary_, RouteFact::Started);
        busy_ = false;
        if (!started || phase_ != Phase::Starting) {
            stop(id());
            return false;
        }
        issued_ = published_ = b.priorSeq;
        timestamp_ = observed_ = b.startNs;
        phase_ = Phase::Live;
        return true;
    }

    // Revoke admission immediately, also on sleep, lease/LED loss or a switch.
    // Idempotent for this active generation. Does not assert quiescence.
    void stop(uint64_t generation) {
        if (generation && generation == id() && phase_ != Phase::Draining)
            phase_ = Phase::Stopping;
    }

    bool drain(uint64_t generation) {
        if (busy_ || !generation || generation != id() ||
            (phase_ != Phase::Stopping && phase_ != Phase::Draining)) return false;
        busy_ = true;
        if (phase_ == Phase::Stopping &&
            ops_.route(ops_.context, boundary_, RouteFact::Quiesced))
            phase_ = Phase::Draining;
        if (phase_ == Phase::Draining && ops_.route(ops_.context, boundary_, RouteFact::Drained)) {
            for (auto &c : cells_) c = {};
            phase_ = Phase::Idle;
        }
        busy_ = false;
        return !id();
    }

    // A zero ticket refuses submission. The two RAW10 extents follow
    // CameraSlots::validLayout. Failed/ambiguous submission requires stop.
    [[nodiscard]] SlotTicket reserve(uint64_t generation, uint32_t slot) {
        if (busy_ || !live() || generation != id() || issued_ == UINT64_MAX || slot > 1 ||
            slot != ((issued_ - boundary_.priorSeq) & 1U) ||
            cells_[slot].stage != Stage::Free) return {};
        const auto &a = boundary_.access;
        auto &c = cells_[slot];
        c.key = {generation, a.lease, ++issued_, a.camera, slot,
                 a.camera == kFront ? 2048U * 1224U : 2640U * 1560U};
        c.stage = Stage::Writing;
        c.proof.generation = generation;
        c.proof.lease = a.lease;
        return c.key;
    }

    bool dmaComplete(SlotTicket t) {
        return advance(t, Stage::Writing, Stage::Completed, SlotFact::DmaComplete);
    }
    bool cpuSynchronized(SlotTicket t) {
        return advance(t, Stage::Completed, Stage::Synced, SlotFact::CpuSynchronized);
    }

    // Completions can arrive in either order. Publish in reservation order,
    // even for frames to be discarded, preserving CameraSlots sequence gaps.
    bool publish(SlotTicket t, const Control &p) {
        auto *c = find(t, Stage::Synced);
        if (!c || published_ == UINT64_MAX || t.sequence != published_ + 1) return false;
        if (!validLayout(p) || p.activeCam != t.camera || p.state != t.camera || p.kernelErr ||
            !(p.availMask & t.camera) || (p.availMask & ~(kFront | kRear)) ||
            p.frameSeq != t.sequence || p.frameSlot != t.slot || p.frameBytes != t.bytes ||
            p.frameTimestampNs <= timestamp_) {
            stop(id());
            return false;
        }
        c->proof.published = p;
        c->stage = Stage::Published;
        published_ = t.sequence;
        timestamp_ = p.frameTimestampNs;
        return true;
    }

    // This retires an unpinned publication. There is no Hold to release.
    bool discard(SlotTicket t) {
        auto *c = find(t, Stage::Published);
        if (!c) return false;
        *c = {};
        return true;
    }

    // True means the sink committed, even if it then requested stop. A failed
    // hold or release requires drain to retire any residual backend ownership.
    bool take(SlotTicket t, SlotSink sink, void *context) {
        auto *c = find(t, Stage::Published);
        if (!c || !sink) return false;
        busy_ = true;
        c->stage = Stage::Held;
        const bool pinned = ops_.confirm(ops_.context, c->key, SlotFact::Hold);
        Sample before{}, after{};
        const bool ready = pinned && live() && capture(*c, before, after);
        if (!ready) stop(id());
        const bool committed = ready && sink(context, before, after, c->proof.destination, c->proof);
        c->proof.destination = {}; // Never retain the private buffer during failed cleanup.
        if (pinned && ops_.confirm(ops_.context, c->key, SlotFact::Release))
            *c = {};
        else
            stop(id());
        busy_ = false;
        return committed;
    }
};

} // namespace gkcam::slots
