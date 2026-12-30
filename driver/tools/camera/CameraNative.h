// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "CameraSelection.h"
#include "CameraSurface.h"
#include <stdbool.h>

typedef struct GKNativeEngine GKNativeEngine;
typedef struct GKNativeFrame GKNativeFrame;

// Provider queue only. Retry a failed CMIO registration pass on the existing
// 100 ms native monitor, never on frame delivery. Zero state is idle.
typedef struct GKRegistrationRetry {
    uint32_t delay, remaining;
    bool closed;
} GKRegistrationRetry;

// Terminal for this provider only. A normal stream stop never closes it.
static inline void gkRegistrationClose(GKRegistrationRetry *state) {
    state->closed = true;
    state->delay = state->remaining = 0;
}

static inline void gkRegistrationResult(GKRegistrationRetry *state, bool complete) {
    if (state->closed) return;
    if (complete) {
        state->delay = state->remaining = 0;
        return;
    }
    const uint32_t delay = state->delay;
    state->delay = !delay ? 1 : delay >= 16 ? 32 : delay * 2;
    state->remaining = state->delay;
}

static inline bool gkRegistrationTick(GKRegistrationRetry *state) {
    return state->remaining && --state->remaining == 0;
}

// Synchronous producer entry points. The context, frame, receipt and copy
// are borrowed for the host call. Never save the sink for a later interrupt.
typedef struct GKNativeSink {
    void *context;
    void (*receive)(void *, const GKNativeFrame *, uint64_t now);
    void (*revoke)(void *, uint64_t generation);
} GKNativeSink;

#ifdef __cplusplus
// The signed host owns exactly one engine per physical route. All calls,
// including backend events, run on the provider queue. Preserve lastId()
// across replacement and retain the engine until teardown has drained.
struct GKNativeEngine {
    const gkcam::CameraBackend backend;
    // Attest current boot, awake, connected, authorized hardware, RAW10
    // support and a fresh detector snapshot for this side. Never probe here.
    bool (*snapshot)(void *, uint32_t, gkcam::dcci::HudStats &);
    // Borrowed CMIO client objects, not credentials. Verify through the
    // host's authority. Pin consent and privacy until unlock. Generation
    // zero is preflight/start. Otherwise also pin this exact lease and LED.
    // A denial holds nothing. Backend ops must be safe inside the interlock.
    bool (*lock)(void *, uint32_t, uint64_t, const uintptr_t *, size_t);
    void (*unlock)(void *);
    gkcam::CameraPipeline pipeline;
    uint32_t active = 0;
    // Queue-confined. Only cancellation may reenter a backend call or send.
    bool busy = false, publishing = false;

    GKNativeEngine(gkcam::CameraBackend b, decltype(snapshot) evidence,
                   decltype(lock) acquire, decltype(unlock) release, uint64_t previous)
        : backend(b), snapshot(evidence), lock(acquire), unlock(release), pipeline(b, previous) {}
};

// Producer retains the original copy and receipt through synchronous render.
struct GKNativeFrame { const gkcam::RawPublication &publication; };

extern "C" {
#endif
bool gkNativeReady(GKNativeEngine *, uint32_t camera);
bool gkNativeAllowed(GKNativeEngine *, uint32_t camera, uintptr_t client);
uint64_t gkNativeBegin(GKNativeEngine *, uint32_t camera, const uintptr_t *clients, size_t count);
void gkNativeStop(GKNativeEngine *, uint32_t camera, uint64_t generation);
bool gkNativeDrain(GKNativeEngine *);
// Pair every successful hold with exactly one release on the same queue.
bool gkNativeHold(GKNativeEngine *, uint32_t camera, uint64_t generation,
                  const uintptr_t *clients, size_t count);
void gkNativeRelease(GKNativeEngine *);
uint64_t gkNativeGeneration(const GKNativeFrame *);
GKCameraSample gkNativeRender(GKNativeEngine *, uint32_t camera, uint64_t generation,
                              const GKNativeFrame *, GKCameraPlanes);
#ifdef __cplusplus
}
#endif
