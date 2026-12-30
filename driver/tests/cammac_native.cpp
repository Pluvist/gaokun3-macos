// SPDX-License-Identifier: BSD-2-Clause-Patent
// Offline test only. No CMIO service, hardware, or authorization changes.
#include "../tools/camera/CameraNative.h"
#include "camera_raw_fixture.h"
#include <algorithm>
#include <cstdlib>

namespace {
struct Host : Backend {
    bool attested = false, locked = false, consent = true;
    bool rearOnline = true;
    unsigned releases = 0;
    SessionSample lastSample = SessionSample::Drop;
    dcci::HudStats hud{};
    static bool snapshot(void *ctx, uint32_t camera, dcci::HudStats &out) {
        auto &b = *static_cast<Host *>(ctx);
        out = b.hud;
        return b.attested && (camera != slots::kRear || b.rearOnline);
    }
    static bool operation(void *ctx, const SessionRoute &route, const Mode &mode, SessionOp op) {
        auto &h = *static_cast<Host *>(ctx);
        if (op == SessionOp::Release) {
            assert(h.owned);
            ++h.releases;
        }
        return Backend::call(&h, route, mode, op);
    }
    static bool lock(void *ctx, uint32_t camera, uint64_t id, const uintptr_t *clients, size_t n) {
        auto &b = *static_cast<Host *>(ctx);
        assert(!b.locked && n);
        if (!b.consent || (id && (camera != b.access.camera || id != b.access.generation ||
                                 !b.owned || !b.lit))) return false;
        for (size_t i = 0; i < n; ++i) if (clients[i] != 7 && clients[i] != 9) return false;
        b.locked = true;
        return true;
    }
    static void unlock(void *ctx) {
        auto &b = *static_cast<Host *>(ctx);
        assert(b.locked);
        b.locked = false;
    }
    bool cancelArm = false;
    static bool start(void *ctx, const SessionRoute &route, const Mode &mode, RawBoundary &out) {
        auto &b = *static_cast<Host *>(ctx);
        assert(b.locked && b.consent && b.attested);
        const bool armed = arm(&b, route, mode, out);
        if (b.cancelArm) gkNativeStop(&b.engine, route.camera + 1, route.id);
        return armed;
    }
    bool revokeInDelivery = false;
    static bool output(void *ctx, const SessionRoute &route, const CameraOutput &out) {
        auto &h = *static_cast<Host *>(ctx);
        if (!Backend::deliver(&h, route, out)) return false;
        h.lastSample = out.sample;
        if (h.revokeInDelivery) {
            const uintptr_t client = 7;
            const auto camera = uint32_t(route.camera + 1);
            gkNativeStop(&h.engine, camera, route.id);
            gkNativeStop(&h.engine, camera, route.id);
            assert(!gkNativeBegin(&h.engine, 3 - camera, &client, 1));
            assert(!gkNativeHold(&h.engine, camera, route.id, &client, 1));
        }
        return true; // The private copy completed even if consent was just lost.
    }
    GKNativeEngine engine{{this, operation, output, start}, snapshot, lock, unlock, 37};

    void render(uint32_t side, uint64_t id, unsigned slot = 0) {
        lastSample = SessionSample::Drop;
        frame(slot);
        const auto &c = publication.before.page;
        Planes dst(c.width, c.height);
        target = &dst.buffer;
        GKCameraPlanes p{c.width, c.height, dst.y.data(), dst.uv.data(),
                         target->y.stride, target->uv.stride};
        const GKNativeFrame f{publication};
        assert(gkNativeGeneration(&f) == id);
        assert(!gkNativeRender(&engine, 3 - side, id, &f, p).generation);
        assert(!gkNativeRender(&engine, side, id - 1, &f, p).generation);
        receipt.heldThroughCopy = false;
        assert(!gkNativeRender(&engine, side, id, &f, p).generation);
        receipt.heldThroughCopy = true;
        auto stamp = gkNativeRender(&engine, side, id, &f, p);
        if (revokeInDelivery) {
            if (stamp.generation) {
                std::fputs("FAIL: revoked delivery returned a publishable stamp during drain\n", stderr);
                std::exit(1);
            }
            target = nullptr;
            return;
        }
        assert(stamp.generation == id && stamp.camera == side && stamp.sequence == sequence &&
               stamp.uptimeNs == mark - 2 && dst.y.front() != 73);
        assert(!gkNativeRender(&engine, side, id, &f, p).generation);
        target = nullptr;
    }
};

// Simulate only the CMIO registry and monitor ticks. Use the production
// retry policy, native evidence, role checks, RAW renderer and final gate.
void registrationRetry(const dcci::HudStats &hud) {
    Host h;
    h.attested = true;
    h.hud = hud;
    auto *e = &h.engine;
    constexpr auto front = slots::kFront, rear = slots::kRear;
    GKRegistrationRetry retry{};
    auto waitForRetry = [&](unsigned ticks) {
        for (unsigned i = 1; i < ticks; ++i) assert(!gkRegistrationTick(&retry));
        assert(gkRegistrationTick(&retry));
        assert(!gkRegistrationTick(&retry));
    };
    auto quiet = [&] {
        for (int i = 0; i < 64; ++i) assert(!gkRegistrationTick(&retry));
    };
    quiet();
    assert(gkNativeReady(e, front) && gkNativeReady(e, rear));
    // Front add failed, rear already registered. No additional discovery
    // events, client requests or frame callbacks during the backoff.
    assert(gkCameraRole(GK3_REAR_UID, "GK3Rear", GK3_TRANSPORT_VIRTUAL, 0, 1, 1) == GKRear);
    assert(gkCameraRole(GK3_REAR_UID, "GK3Rear", GK3_TRANSPORT_BUILTIN, 1, 0, 1) == GKRejected);
    for (unsigned ticks : {1u, 2u, 4u, 8u, 16u, 32u, 32u}) {
        gkRegistrationResult(&retry, false);
        waitForRetry(ticks);
        assert(gkNativeReady(e, front) && gkNativeReady(e, rear));
        assert(!h.armed && !h.owned && !h.lit);
    }
    gkRegistrationResult(&retry, true);
    quiet();
    const uintptr_t client = 7;
    auto begin = [&] { return gkNativeBegin(e, front, &client, 1); };
    h.consent = false;
    assert(!begin() && !h.armed);
    h.consent = true;
    const auto id = begin();
    assert(id && !begin() && h.armed == 1);
    h.render(front, id);
    assert(h.lastSample == SessionSample::First && gkNativeHold(e, front, id, &client, 1));
    gkNativeRelease(e);
    // A failed rear removal must not disturb an active front stream.
    h.rearOnline = false;
    gkRegistrationResult(&retry, false);
    waitForRetry(1);
    assert(!gkNativeReady(e, rear) && gkNativeReady(e, front));
    gkRegistrationResult(&retry, false);
    h.rearOnline = true;
    assert(gkNativeReady(e, rear));
    gkRegistrationResult(&retry, true); // explicit successful refresh wins
    quiet();
    h.render(front, id, 1);
    h.consent = false;
    assert(h.lastSample == SessionSample::Next && !gkNativeHold(e, front, id, &client, 1));
    assert(h.armed == 1 && h.stopped == 1 && !h.owned && !h.lit);
    std::puts("CAMMAC registration: retry backoff, external rear, First, duplicate start and final denial passed");
}

// Shutdown can overlap both a pending retry and a deferred stop. A late
// discovery failure must never schedule registration on the closing owner.
void registrationShutdown(const dcci::HudStats &hud) {
    Host h;
    h.attested = true;
    h.hud = hud;
    auto *e = &h.engine;
    constexpr auto front = slots::kFront;
    const uintptr_t client = 7;
    const auto id = gkNativeBegin(e, front, &client, 1);
    assert(id);
    h.render(front, id);
    assert(h.lastSample == SessionSample::First && gkNativeHold(e, front, id, &client, 1));
    gkNativeRelease(e);
    GKRegistrationRetry retry{};
    gkRegistrationResult(&retry, false);
    h.draining = true;
    gkRegistrationClose(&retry);
    gkNativeStop(e, front, id);
    assert(h.stopped == 1 && h.owned && h.lit && !h.releases);
    // Model a failed late refresh, followed by silence. The real monitor
    // must keep draining even while admission and registration stay shut.
    gkRegistrationResult(&retry, false);
    for (unsigned tick = 1; tick <= 64; ++tick) {
        assert(!gkNativeDrain(e));
        if (gkRegistrationTick(&retry)) {
            std::fprintf(stderr, "FAIL: registration rearmed during shutdown, tick=%u, stops=%u, releases=%u\n",
                         tick, h.stopped, h.releases);
            std::exit(65);
        }
        assert(!gkNativeHold(e, front, id, &client, 1));
        assert(h.stopped == 1 && h.armed == 1 && h.owned && h.lit && !h.releases);
    }
    h.draining = false;
    assert(gkNativeDrain(e) && gkNativeDrain(e) && h.releases == 1 && !h.owned && !h.lit);
    assert(h.stopped == 1 && h.delivered == 1);
    gkRegistrationClose(&retry);
    gkRegistrationResult(&retry, true);
    gkRegistrationResult(&retry, false);
    assert(retry.closed && !retry.remaining && !retry.delay && !gkRegistrationTick(&retry));
    std::puts("CAMMAC shutdown: 64 drain retries, late discovery suppressed, one release passed");
}

// A private copy is not a CMIO send. Lose just the rear endpoint between
// those two operations, then let it return before its old lease has drained.
void rearReconnect(const dcci::HudStats &hud) {
    Host h;
    h.attested = true;
    h.hud = hud;
    auto *e = &h.engine;
    const uintptr_t client = 7;
    constexpr auto front = slots::kFront, rear = slots::kRear;
    auto begin = [&](uint32_t side) { return gkNativeBegin(e, side, &client, 1); };
    auto hold = [&](uint32_t side, uint64_t id) { return gkNativeHold(e, side, id, &client, 1); };
    auto first = [&](uint32_t side, uint64_t id, unsigned slot = 0) {
        h.render(side, id, slot);
        assert(h.lastSample == SessionSample::First && hold(side, id) && h.locked);
        gkNativeRelease(e);
        assert(!h.locked && h.owned && h.lit);
    };

    const auto initial = begin(front);
    assert(initial && !begin(rear));
    first(front, initial);
    gkNativeStop(e, front, initial);
    assert(h.stopped == 1 && h.releases == 1);

    const auto lost = begin(rear);
    assert(lost > initial);
    h.render(rear, lost);
    assert(h.lastSample == SessionSample::First);
    h.rearOnline = false;
    h.draining = true;
    assert(gkNativeReady(e, front) && !gkNativeReady(e, rear));
    assert(!hold(rear, lost) && !h.locked);
    // Neither stop nor a later begin/drain may be needed to start cleanup.
    assert(h.stopped == 2 && h.releases == 1 && h.owned && h.lit);
    gkNativeStop(e, rear, lost);
    assert(!begin(front) && !gkNativeDrain(e));
    h.rearOnline = true;
    assert(gkNativeReady(e, rear) && !begin(rear));
    assert(h.owned && h.lit && h.stopped == 2 && h.releases == 1);
    h.draining = false;
    assert(gkNativeDrain(e) && !h.owned && !h.lit && h.releases == 2);

    const auto next = begin(rear);
    assert(next > lost);
    gkNativeStop(e, rear, lost);
    assert(!hold(rear, lost) && h.owned && !h.locked);
    // Submit the previous generation with a fresh caller token, then discard
    // the new generation's incomplete slot zero instead of retrying that copy.
    {
        const auto &page = h.publication.before.page;
        Planes dst(page.width, page.height);
        const GKCameraPlanes p{dst.w, dst.h, dst.y.data(), dst.uv.data(),
                               dst.buffer.y.stride, dst.buffer.uv.stride};
        auto reject = [&](uint64_t source) {
            const GKNativeFrame frame{h.publication};
            assert(gkNativeGeneration(&frame) == source);
            h.target = &dst.buffer;
            assert(!gkNativeRender(e, rear, next, &frame, p).generation);
            h.target = nullptr;
            for (const auto *plane : {&dst.y, &dst.uv})
                assert(std::all_of(plane->begin(), plane->end(), [](Byte b) { return b == 73; }));
            assert(h.delivered == 2 && h.stopped == 2);
        };
        reject(lost);
        h.frame(0);
        h.receipt.dmaComplete = false;
        reject(next);
        // The broker rechecks access even after a render without a sample.
        assert(hold(rear, next) && h.locked);
        gkNativeRelease(e);
    }
    // Slot one is now the first deliverable frame. The sequence gap is valid.
    first(rear, next, 1);
    h.render(rear, next, 0);
    assert(h.lastSample == SessionSample::Next && hold(rear, next));
    gkNativeRelease(e);
    gkNativeStop(e, rear, next);
    h.rearOnline = false;
    assert(!begin(rear) && !h.owned && h.releases == 3);
    const auto back = begin(front);
    assert(back > next);
    first(front, back);
    gkNativeStop(e, front, back);
    gkNativeStop(e, front, back);
    assert(gkNativeDrain(e) && !h.locked && !h.lit && !h.owned);
    assert(h.stopped == 4 && h.releases == 4 && h.armed == 4 && h.delivered == 5);
    std::puts("CAMMAC rear reconnect: pre-send loss, delayed drain, stale copy, First/Next and release passed");
}
} // namespace

int main() {
    Host h;
    auto *e = &h.engine;
    const uintptr_t clients[] = {7, 9}, denied[] = {7, 8};
    auto begin = [&](uint32_t side) { return gkNativeBegin(e, side, clients, 2); };
    h.hud.stage = 9;
    h.hud.front_hi846 = 0x846;
    h.hud.front_s5k4h7 = -1;
    h.hud.rear_ov13b10 = 0x560d42;
    h.hud.rear_s5k3l6 = -1;
    assert(!gkNativeReady(e, 1) && !begin(2));
    h.attested = true;
    for (int alternate : {0, -2, -3, 1}) {
        h.hud.front_s5k4h7 = alternate;
        assert(!gkNativeReady(e, 1) && !begin(1) && gkNativeReady(e, 2));
    }
    h.hud.front_s5k4h7 = -1;
    h.hud.stage = 8;
    assert(!begin(1) && !begin(2));
    h.hud.stage = 9;
    assert(!begin(3) && !gkNativeBegin(e, 1, nullptr, 0));
    assert(gkNativeAllowed(e, 1, 7) && !gkNativeAllowed(e, 2, 8));
    assert(!gkNativeBegin(e, 1, denied, 2) && !h.armed && !h.owned);
    h.badProfile = h.draining = true;
    assert(!begin(1) && h.owned && h.lit && !h.locked);
    assert(!begin(2) && !gkNativeDrain(e));
    h.draining = h.badProfile = false;
    assert(gkNativeDrain(e) && !h.owned && !h.lit);
    const auto front = begin(1);
    assert(front == 39 && !begin(2) && !begin(1));
    h.render(1, front);
    assert(gkNativeHold(e, 1, front, clients, 2) && h.locked);
    gkNativeRelease(e);
    assert(!h.locked && !gkNativeHold(e, 1, front, denied, 2));
    assert(!h.owned && !h.lit);
    const auto rear = begin(2);
    assert(rear > front);
    // Preserve the old copy and receipt independently of later captures.
    const Bytes saved = h.bytes;
    auto proof = h.receipt;
    proof.destination = {saved.data(), saved.size()};
    auto late = h.publication;
    late.copy = proof.destination;
    late.receipt = &proof;
    const GKNativeFrame old{late};
    assert(!gkNativeRender(e, 2, rear, &old, {}).generation);
    gkNativeStop(e, 1, front);
    assert(!gkNativeHold(e, 2, front, clients, 2) && h.owned && h.lit);
    h.render(2, rear);
    h.consent = false;
    h.draining = true;
    assert(!gkNativeHold(e, 2, rear, clients, 2) && !gkNativeDrain(e));
    assert(!begin(1) && h.lit);
    h.draining = false;
    assert(gkNativeDrain(e) && !h.owned && !h.lit && !begin(1));
    h.consent = true;
    const auto next = begin(1);
    assert(next > rear && gkNativeGeneration(&old) == front);
    gkNativeStop(e, 1, front);
    gkNativeStop(e, 2, rear);
    Planes unused(late.before.page.width, late.before.page.height);
    const GKCameraPlanes valid{unused.w, unused.h, unused.y.data(), unused.uv.data(),
                              unused.buffer.y.stride, unused.buffer.uv.stride};
    assert(!gkNativeRender(e, 1, next, &old, valid).generation && unused.y.front() == 73);
    assert(!gkNativeHold(e, 1, front, clients, 2) && h.owned && h.lit);
    h.lit = false;
    assert(!gkNativeHold(e, 1, next, clients, 2) && !h.owned);
    const auto last = begin(2);
    h.attested = false;
    assert(last > next && !gkNativeHold(e, 2, last, clients, 2));
    assert(gkNativeDrain(e) && !h.owned && !h.locked && h.delivered == 2);
    h.attested = true;
    const auto revoked = begin(1);
    const auto stops = h.stopped;
    h.revokeInDelivery = h.draining = true;
    h.render(1, revoked);
    assert(h.stopped == stops + 1 && h.owned && h.lit);
    for (int i = 0; i < 3; ++i) {
        gkNativeStop(e, 1, revoked);
        assert(!begin(1) && !begin(2) && !gkNativeDrain(e));
        assert(h.stopped == stops + 1 && h.owned);
    }
    h.revokeInDelivery = h.draining = false;
    assert(gkNativeDrain(e) && gkNativeDrain(e));
    const auto replacement = begin(2);
    assert(replacement > revoked && !begin(2));
    h.render(2, replacement);
    assert(gkNativeHold(e, 2, replacement, clients, 2) && h.locked);
    assert(!gkNativeHold(e, 2, replacement, clients, 2));
    assert(!begin(1) && h.locked && h.owned);
    // Synchronous cancellation inside the final CMIO publication body.
    gkNativeStop(e, 2, replacement);
    gkNativeStop(e, 2, replacement);
    assert(h.locked && h.owned && h.lit && h.stopped == stops + 1);
    assert(!begin(1) && !gkNativeDrain(e) && !gkNativeAllowed(e, 1, 7));
    assert(!gkNativeHold(e, 2, replacement, clients, 2));
    gkNativeRelease(e);
    assert(!h.locked && !h.owned && !h.lit && h.stopped == stops + 2);
    const auto restarted = begin(1);
    assert(restarted > replacement);
    gkNativeStop(e, 2, replacement);
    gkNativeStop(e, 1, restarted);
    gkNativeStop(e, 1, restarted);
    assert(gkNativeDrain(e) && h.stopped == stops + 3);
    h.cancelArm = true;
    assert(!begin(2) && !h.owned && !h.lit && !h.locked && gkNativeDrain(e));
    h.cancelArm = false;
    const auto retry = begin(2);
    assert(retry > restarted);
    gkNativeStop(e, 2, retry);
    assert(gkNativeDrain(e));
    rearReconnect(h.hud);
    registrationRetry(h.hud);
    registrationShutdown(h.hud);
    std::puts("CAMMAC reentry: delivery and publication revocation, late front/rear, duplicate start/stop passed");
    std::puts("CAMMAC native: both RAW routes, evidence, gate, stale frames, revoke, drain and restart passed");
}
