// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

#include "CameraSession.h"
#include "CameraGrid.h"
#include "GaokunCciAdapter.h"
#include "CameraNv12.h"
#include "CameraRawCapture.h"

namespace gkcam {

// The generation and sensor come from the submitted buffer, never the
// current selection at completion time. Timestamps use the host clock.
struct CaptureKey {
    uint64_t generation, sequence, hostNs;
    Sensor sensor;
};

struct IfeImage {
    CaptureKey key;
    bool completedAndCoherent;
    IspDomain format;
    const uint8_t *mapping;
    size_t bytes, width, height, stride;
    const IspObservation *statistics;
    // Optional original grid in place of a precomputed observation.
    // The IFE must complete all stripes before handing off its buffers.
    const GridCapture *grid = nullptr;
};

struct CameraOutput {
    CaptureKey key;
    Nv12View image;
    SessionSample sample;
    // A suggestion for a later IFE request in this generation. Zero kelvin
    // means skip. Do not apply white balance to the already processed NV12.
    IspPlan next;
    // Only the RAW path applies software colour correction to this frame.
    IspPlan applied{};
};

struct CameraBackend {
    void *context;
    bool (*perform)(void *, const SessionRoute &, const Mode &, SessionOp);
    // Must check the current lease, permission and LED atomically with
    // handoff. All views expire on return unless separately retained.
    bool (*deliver)(void *, const SessionRoute &, const CameraOutput &);
    // Replaces SessionOp::Start only for RAW. Verify the requested route,
    // light, authorization, packing and slot contract BEFORE starting DMA.
    // Return the original pre-arm boundary, even with asynchronous delivery.
    bool (*startRaw)(void *, const SessionRoute &, const Mode &, RawBoundary &) = nullptr;
};

struct CameraRequest {
    Position position = Position::Front;
    size_t mode = 0;
    bool hardwareRotated180 = false;
    bool mirrorPreview = false;
};

// Single work loop per shared IFE. The physical backend owns the privacy
// interlock and DMA buffers. Stop and finish draining before destruction.
class CameraPipeline {
    CameraBackend backend_;
    CameraSession session_;
    IspHistory history_;
    const Mode *mode_ = nullptr;
    Sensor sensor_ = Sensor::None;
    unsigned rotation_ = 0;
    bool mirror_ = false;
    uint64_t lastNs_ = 0;
    const IfeImage *pending_ = nullptr;
    const Nv12Buffer *target_ = nullptr;
    Nv12View input_{};
    slots::CameraSlots slots_;
    const RawPublication *rawPending_ = nullptr;
    bool raw_ = false;

    static bool perform(void *ctx, const SessionRoute &route, SessionOp op) {
        auto &p = *static_cast<CameraPipeline *>(ctx);
        if (p.raw_) {
            if (op == SessionOp::Start) {
                RawBoundary boundary{};
                return p.backend_.startRaw(p.backend_.context, route, *p.mode_, boundary) &&
                       boundary.packing == RawPacking::Csi2Raw10 &&
                       boundary.access.generation == route.id &&
                       boundary.access.camera == (route.camera ? slots::kRear : slots::kFront) &&
                       p.slots_.begin(boundary.access, boundary.priorSequence, boundary.startNs);
            }
            if (op == SessionOp::Stop) p.slots_.stop(route.id);
        }
        return p.backend_.perform(p.backend_.context, route, *p.mode_, op);
    }

    static bool emit(void *ctx, const SessionRoute &route, uint64_t seq, SessionSample sample) {
        auto &p = *static_cast<CameraPipeline *>(ctx);
        if (p.raw_) {
            if (!p.rawPending_ || !p.target_) return false;
            const auto &f = *p.rawPending_;
            if (route.id != f.before.access.generation || seq != f.before.page.frameSeq ||
                route.module != p.sensor_) return false;
            CameraOutput out{{route.id, seq, f.before.page.frameTimestampNs, route.module},
                             {}, sample, {}};
            if (!raw_capture_detail::render(f, route.module, p.history_, *p.target_,
                                            out.image, out.applied)) return false;
            return p.backend_.deliver(p.backend_.context, route, out);
        }
        const auto &frame = *p.pending_;
        const auto &key = frame.key;
        Nv12View view{};
        if (route.id != key.generation || route.module != key.sensor || seq != key.sequence ||
            !nv12Orient(p.input_, p.rotation_, p.mirror_, p.target_, view))
            return false;
        const IspFrame expected{route.module, route.id, seq};
        const auto next = frame.grid
            ? updateCameraGrid(p.history_, expected, frame.statistics ? nullptr : frame.grid)
            : p.history_.update(expected, frame.statistics);
        const CameraOutput out{key, view, sample, next};
        if (!p.backend_.deliver(p.backend_.context, route, out)) return false;
        p.lastNs_ = key.hostNs;
        return true;
    }

public:
    explicit CameraPipeline(CameraBackend backend, uint64_t previous = 0)
        : backend_(backend), session_({this, perform, emit}, previous) {}

    void setAwake(bool value) { session_.setAwake(value); }
    void setConnected(bool value) { session_.setConnected(value); }
    uint64_t id() const { return session_.id(); }
    uint64_t lastId() const { return session_.lastId(); }
    bool poll(uint64_t id) { return session_.poll(id); }
    bool stop(uint64_t id) { return session_.stop(id); }

    // A failed front probe never silently opens a rear camera.
    uint64_t start(const CciSample *samples, size_t count, CameraRequest request = {}) {
        Detection hit{};
        if (id() || pending_) return 0;
        return decodeProbe(probePlan(request.position), samples, count, &hit) == ProbeStatus::Match
            ? begin(hit, request) : 0;
    }

    uint64_t startHud(const dcci::HudStats &snapshot, CameraRequest request = {}) {
        Detection hit{};
        if (id() || pending_) return 0;
        return dcci::decodeHud(request.position, snapshot, &hit) == ProbeStatus::Match
            ? begin(hit, request) : 0;
    }

    // v1 layouts only cover these two detected modules. Do not substitute
    // a different sensor simply because its resolution happens to match.
    uint64_t startRawHud(const dcci::HudStats &snapshot, Position position = Position::Front) {
        if (id() || pending_ || rawPending_ || !backend_.startRaw) return 0;
        Detection hit{};
        if (dcci::decodeHud(position, snapshot, &hit) != ProbeStatus::Match) return 0;
        const bool rear = position == Position::Rear;
        if (hit.sensor != (rear ? Sensor::Ov13b10 : Sensor::Hi846)) return 0;
        return begin(hit, {position, rear ? 3u : 0u}, true);
    }

private:
    uint64_t begin(Detection hit, CameraRequest request, bool raw = false) {
        if (!backend_.perform || !backend_.deliver ||
            (request.position == Position::Rear && request.mirrorPreview)) return 0;
        const auto *chosen = modeAt(hit.sensor, request.mode);
        if (!chosen) return 0;
        raw_ = raw;
        mode_ = chosen;
        sensor_ = hit.sensor;
        rotation_ = (identityFor(sensor_)->mounted_rotation_ccw +
                     (request.hardwareRotated180 ? 180 : 0)) % 360;
        mirror_ = request.mirrorPreview;
        lastNs_ = 0;
        history_.reset();
        return session_.start(positionIndex(hit.position), hit.sensor);
    }

public:
    // The producer's monotonic clock is in uptime nanoseconds, the same
    // unit used by CaptureKey. Revalidate permission before touching the copy.
    SessionSample submitRaw(const RawPublication &frame, const Nv12Buffer &target) {
        if (!raw_ || rawPending_ || !session_.streaming()) return SessionSample::Drop;
        const auto result = slots_.check(frame.before, frame.after, frame.copy, frame.receipt);
        if (result.status != slots::Status::Accepted) {
            if (!slots_.live()) stop(id());
            return SessionSample::Drop;
        }
        rawPending_ = &frame;
        target_ = &target;
        const auto sample = session_.complete(frame.before.access.generation,
                                              frame.before.page.frameSeq, true);
        rawPending_ = nullptr;
        target_ = nullptr;
        return sample;
    }

    // A malformed input is discarded. A bad output mapping or refused
    // handoff closes the stream, since the sink is no longer usable.
    SessionSample submit(const IfeImage &frame, const Nv12Buffer *target = nullptr) {
        const auto &key = frame.key;
        if (raw_ || pending_ || !session_.streaming() || key.generation != id())
            return SessionSample::Drop;
        pending_ = &frame;
        target_ = target;
        const bool valid = frame.completedAndCoherent && key.sensor == sensor_ &&
            key.hostNs > lastNs_ && frame.format == IspDomain::Nv12Full601 &&
            frame.width == mode_->width && frame.height == mode_->height &&
            nv12FromIfe(frame.mapping, frame.bytes, frame.width, frame.height, frame.stride, input_);
        const auto result = session_.complete(key.generation, key.sequence, valid);
        input_ = {};
        pending_ = nullptr;
        target_ = nullptr;
        return result;
    }
};

} // namespace gkcam
