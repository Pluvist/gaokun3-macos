// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "CameraNative.h"

using namespace gkcam;

namespace {
bool available(const GKNativeEngine *e) { return e && !e->busy && !e->publishing; }

struct Call {
    GKNativeEngine *e;
    explicit Call(GKNativeEngine *engine) : e(engine) { e->busy = true; }
    ~Call() { e->busy = false; }
};

bool drain(GKNativeEngine *e) {
    if (e->active) return false;
    const auto id = e->pipeline.id();
    return !id || e->pipeline.stop(id);
}
} // namespace

static bool evidence(GKNativeEngine *e, uint32_t camera, dcci::HudStats &hud) {
    if (!e || (camera != slots::kFront && camera != slots::kRear) ||
        !e->backend.perform || !e->backend.startRaw || !e->backend.deliver ||
        !e->snapshot || !e->lock || !e->unlock ||
        !e->snapshot(e->backend.context, camera, hud)) return false;
    const bool rear = camera == slots::kRear;
    Detection hit{};
    return (rear ? hud.rear_s5k3l6 : hud.front_s5k4h7) == int32_t(dcci::CciFailure::AckLost) &&
           dcci::decodeHud(rear ? Position::Rear : Position::Front, hud, &hit) == ProbeStatus::Match &&
           hit.sensor == (rear ? Sensor::Ov13b10 : Sensor::Hi846);
}

static bool acquire(GKNativeEngine *e, uint32_t camera, uint64_t id,
                    const uintptr_t *clients, size_t count) {
    if (!e || !e->lock || !e->unlock || !clients || !count) return false;
    for (size_t i = 0; i < count; ++i) if (!clients[i]) return false;
    return e->lock(e->backend.context, camera, id, clients, count);
}

bool gkNativeReady(GKNativeEngine *e, uint32_t camera) {
    if (!available(e)) return false;
    Call call(e);
    dcci::HudStats hud{};
    return evidence(e, camera, hud);
}

void gkNativeRelease(GKNativeEngine *e) {
    if (!e || e->busy || !e->publishing) return;
    Call call(e);
    e->unlock(e->backend.context);
    e->publishing = false;
    if (!e->active) drain(e);
}

bool gkNativeAllowed(GKNativeEngine *e, uint32_t camera, uintptr_t client) {
    if (!available(e)) return false;
    Call call(e);
    dcci::HudStats hud{};
    if (!evidence(e, camera, hud) || !acquire(e, camera, 0, &client, 1)) return false;
    e->unlock(e->backend.context);
    return true;
}

bool gkNativeDrain(GKNativeEngine *e) {
    if (!available(e)) return false;
    Call call(e);
    return drain(e);
}

uint64_t gkNativeBegin(GKNativeEngine *e, uint32_t camera, const uintptr_t *clients, size_t count) {
    if (!available(e)) return 0;
    Call call(e);
    dcci::HudStats first{}, hud{};
    if (!drain(e) || !evidence(e, camera, first) ||
        !acquire(e, camera, 0, clients, count)) return 0;
    uint64_t id = 0;
    if (evidence(e, camera, hud)) {
        e->pipeline.setAwake(true);
        e->pipeline.setConnected(true);
        e->active = camera;
        id = e->pipeline.startRawHud(hud, camera == slots::kFront ? Position::Front : Position::Rear);
        if (!id) e->active = 0;
    }
    e->unlock(e->backend.context);
    return e->active ? id : 0;
}

static bool matches(GKNativeEngine *e, uint32_t camera, uint64_t id) {
    return e && camera && e->active == camera && id && id == e->pipeline.id();
}

void gkNativeStop(GKNativeEngine *e, uint32_t camera, uint64_t id) {
    if (!matches(e, camera, id)) return;
    e->active = 0;
    // The CMIO body still holds the host lock. Close admission now and
    // unwind after unlock. CameraSession handles nested stop during RAW emit.
    if (e->publishing) return;
    if (e->busy) { e->pipeline.stop(id); return; }
    Call call(e);
    e->pipeline.stop(id);
}

bool gkNativeHold(GKNativeEngine *e, uint32_t camera, uint64_t id,
                  const uintptr_t *clients, size_t count) {
    if (!available(e) || !matches(e, camera, id)) return false;
    Call call(e);
    if (acquire(e, camera, id, clients, count)) {
        e->publishing = true;
        dcci::HudStats hud{};
        if (evidence(e, camera, hud) && matches(e, camera, id) &&
            e->pipeline.poll(id) && matches(e, camera, id)) return true;
        e->unlock(e->backend.context);
        e->publishing = false;
    }
    e->active = 0;
    drain(e);
    return false;
}

uint64_t gkNativeGeneration(const GKNativeFrame *frame) {
    return frame ? frame->publication.before.access.generation : 0;
}

GKCameraSample gkNativeRender(GKNativeEngine *e, uint32_t camera, uint64_t id,
                              const GKNativeFrame *frame, GKCameraPlanes planes) {
    if (!available(e) || !matches(e, camera, id) || gkNativeGeneration(frame) != id) return {};
    Call call(e);
    const auto sample = submitRawToSurface(e->pipeline, frame->publication, id, planes);
    if (!e->pipeline.id()) e->active = 0;
    // A nested stop can leave id() nonzero during a deferred drain.
    return matches(e, camera, id) ? sample : GKCameraSample{};
}
