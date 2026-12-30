// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

#include "CameraPipeline.h"
#include "CameraSlotOwner.h"

namespace gkcam {

// In-process event from the producer, never a reinterpretation of GCAM v1.
// Save the ticket at submission and latch bus status before acknowledgement.
// Success requires an identified, error-free request and full buffer. Neither
// that verdict nor the bus indication replaces the independent SlotOwnerOps.
enum class RdiResult : uint8_t { Unknown, Success, Cancelled, Failed };

struct RdiCompletion {
    slots::SlotTicket submitted;
    RdiResult result;
    RawPacking packing;
    uint32_t bus0, bus1;
    slots::Control publication;
};

// GaokunCamera.cpp userland stream polling loop, VFE Lite RDI0 only.
// This is a candidate completion, not evidence of coherency or a slot pin.
inline constexpr bool rdiDone(uint32_t bus0, uint32_t bus1) {
    return (bus1 & 1U) || (bus0 & (1U << 5));
}

// One serialized loop and one outstanding RDI0 write, as in the bounded
// ping-pong producer. The next reserve is allowed only after release.
// Backend startRaw MUST prepare the route and snapshot its boundary without
// arming. Every arm/rearm needs a nonzero ticket from reserve, saved by value.
// On ambiguous submission, timeout or authority loss call stop immediately.
// Only stop, loss of connectivity or sleep may reenter from callbacks.
// Poll independently of frame arrival. Keep all operations and buffers alive
// and retry stop until id() is zero. Backend Stop quiesces the writer, then
// owner Quiesced/Drained retire outstanding tickets before backend Drain.
// A pending release must be resolved there, never by releasing a second time.
class CameraRawRoute {
    CameraBackend backend_;
    slots::CameraSlotOwner owner_;
    CameraPipeline pipeline_;
    slots::SlotTicket pending_{};
    // This route cannot arm the next write until after the prior hold.
    // A timestamp merely newer than the last frame can still predate that arm.
    uint64_t lastObservedNs_ = 0;
    bool completing_ = false;

    static bool perform(void *ctx, const SessionRoute &route, const Mode &mode, SessionOp op) {
        auto &r = *static_cast<CameraRawRoute *>(ctx);
        if (op == SessionOp::Stop) {
            r.owner_.stop(route.id);
            // submitRaw can unwind from poll or deliver while a slot is pinned.
            // Close admission now and defer physical teardown until take returns.
            if (r.completing_) return false;
            r.pending_ = {};
        }
        if (op == SessionOp::Drain && r.owner_.id() && !r.owner_.drain(route.id))
            return false;
        return r.backend_.perform(r.backend_.context, route, mode, op);
    }

    static bool prepare(void *ctx, const SessionRoute &route, const Mode &mode, RawBoundary &b) {
        auto &r = *static_cast<CameraRawRoute *>(ctx);
        return r.backend_.startRaw(r.backend_.context, route, mode, b) &&
               b.packing == RawPacking::Csi2Raw10 && b.access.generation == route.id &&
               b.access.camera == (route.camera ? slots::kRear : slots::kFront) &&
               r.owner_.begin({b.access, b.priorSequence, b.startNs});
    }

    static bool deliver(void *ctx, const SessionRoute &route, const CameraOutput &out) {
        auto &r = *static_cast<CameraRawRoute *>(ctx);
        return r.owner_.live() && r.owner_.id() == route.id &&
               r.backend_.deliver(r.backend_.context, route, out);
    }

    struct Handoff {
        CameraRawRoute &route;
        const Nv12Buffer &target;
        SessionSample result = SessionSample::Drop;
    };

    static bool submit(void *ctx, const slots::Sample &before, const slots::Sample &after,
                       slots::RawCopy copy, const slots::Receipt &receipt) {
        auto &h = *static_cast<Handoff *>(ctx);
        // submitRaw checks CameraSlots and rechecks the session before rendering.
        h.result = h.route.pipeline_.submitRaw({before, after, copy, &receipt}, h.target);
        if (h.result == SessionSample::Drop) return false;
        h.route.lastObservedNs_ = after.observedNs;
        return true;
    }

    bool matches(const slots::SlotTicket &t) const {
        return t.generation && t.generation == pending_.generation && t.lease == pending_.lease &&
               t.sequence == pending_.sequence && t.camera == pending_.camera &&
               t.slot == pending_.slot && t.bytes == pending_.bytes;
    }

public:
    explicit CameraRawRoute(CameraBackend backend, slots::SlotOwnerOps ops, uint64_t previous = 0)
        : backend_(backend), owner_(ops), pipeline_({this, perform, deliver, prepare}, previous) {}

    uint64_t id() const { return pipeline_.id(); }
    uint64_t lastId() const { return pipeline_.lastId(); }
    void setConnected(bool value) {
        owner_.setConnected(value);
        pipeline_.setConnected(value);
    }
    void setAwake(bool value) {
        if (!value) owner_.stop(id());
        pipeline_.setAwake(value);
    }
    bool stop(uint64_t generation) {
        owner_.stop(generation);
        return pipeline_.stop(generation);
    }
    bool poll(uint64_t generation) {
        return !completing_ && owner_.live() && pipeline_.poll(generation);
    }
    uint64_t start(const dcci::HudStats &hud, Position position) {
        if (completing_ || owner_.id() || !backend_.perform || !backend_.deliver ||
            !backend_.startRaw) return 0;
        return pipeline_.startRawHud(hud, position);
    }
    [[nodiscard]] slots::SlotTicket reserve(uint64_t generation, uint32_t slot) {
        if (pending_.generation || !poll(generation)) return {};
        pending_ = owner_.reserve(generation, slot);
        return pending_;
    }

    // Only terminal events enter here. Ignore foreign or duplicate callbacks
    // without consuming the live ticket. A matching failure closes this route.
    // A committed frame stays committed even if release subsequently fails.
    SessionSample complete(RdiCompletion event, const Nv12Buffer &target) {
        const auto t = event.submitted;
        if (completing_ || !owner_.live() || !matches(t)) return SessionSample::Drop;
        completing_ = true;
        pending_ = {};
        Handoff handoff{*this, target};
        if (event.result != RdiResult::Success || event.packing != RawPacking::Csi2Raw10 ||
            !rdiDone(event.bus0, event.bus1) ||
            event.publication.frameTimestampNs <= lastObservedNs_ ||
            !pipeline_.poll(t.generation) ||
            !owner_.dmaComplete(t) || !owner_.cpuSynchronized(t) ||
            !owner_.publish(t, event.publication) || !owner_.take(t, submit, &handoff))
            owner_.stop(t.generation);
        completing_ = false;
        // A final UINT64_MAX publication may commit. After take releases
        // its hold, retire the exhausted writer even for direct route users.
        if (!owner_.live() || t.sequence == UINT64_MAX) stop(t.generation);
        return handoff.result;
    }
};

} // namespace gkcam
