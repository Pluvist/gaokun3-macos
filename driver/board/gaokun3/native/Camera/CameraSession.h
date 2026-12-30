// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

#include "CameraSensor.h"

namespace gkcam {

// Board topology: gaokun-android/docs/dev/camera.md sections I-II,
// linux-patches/patches/{camera/0046*,dts/0015*,dts/0033*,dts/0034*}.
using SessionModule = Sensor;
struct SessionRoute {
    uint64_t id;
    SessionModule module;
    uint8_t camera; // 0 front, 1 rear
    uint8_t phy;
};

enum class SessionOp : uint8_t {
    Allowed, Claim, Owned, LedOn, LedLit, PowerOn, Start,
    Stop, Drain, PowerOff, LedOff, Release, None
};
enum class SessionSample : uint8_t { Drop, First, Next };

// Synchronous acknowledgments. Allowed checks OS consent, exact detected
// module and supported backend. Claim atomically reserves the module, LED
// and shared CSI/IFE route or leaves nothing held. Owned verifies this lease.
// LedLit needs independent confirmation. Undo operations must be idempotent,
// scoped to this lease (even after loss), and safe after partial activation.
// Stop quiesces producers. Drain confirms all outstanding buffers returned.
// Return false during pending cleanup. Never wait for work on this loop.
// Async work must copy the route at submission, including its original id.
struct SessionOps {
    void *context = nullptr;
    bool (*perform)(void *, const SessionRoute &, SessionOp) = nullptr;
    // Commit the verified buffer keyed by (route.id, frame) synchronously.
    // Interlock with revocation at handoff. False means no delivery, close.
    bool (*emit)(void *, const SessionRoute &, uint64_t, SessionSample) = nullptr;
};

// One long-lived instance per shared route, called on a serialized work loop.
// On revocation or LED loss call stop(id) immediately. Also poll periodically
// without frames. Keep the backend alive and retry stop until id() is zero.
class CameraSession {
    using Op = SessionOp;
    SessionOps ops_;
    SessionRoute route_{};
    uint64_t lastId_, sequence_ = 0;
    Op undo_ = Op::None;
    bool busy_ = false, cancelled_ = false, live_ = false, seen_ = false;
    bool awake_ = false, connected_ = false;

    static bool matches(unsigned camera, SessionModule m) {
        const auto *c = identityFor(m);
        return c && positionIndex(c->position) == camera;
    }

    bool call(Op op) { return ops_.perform(ops_.context, route_, op); }
    bool check(Op op) { return call(op) && !cancelled_; }
    bool owned() { return check(Op::Allowed) && check(Op::Owned); }
    bool safe() { return owned() && check(Op::LedLit); }

    bool enable(Op action, Op undo) {
        // Even a timed-out Start may have initiated DMA.
        undo_ = undo;
        return check(action);
    }

    void availability(bool &flag, bool value) {
        flag = value;
        if (!value && id() && !cancelled_)
            stop(id());
    }

    bool unwind() {
        // Stop can itself return cancelled requests synchronously, as in
        // android_device_huawei_gaokun3/camera/Session.cpp. Close admission first.
        cancelled_ = true;
        live_ = seen_ = false;
        while (undo_ != Op::None && call(undo_)) {
            switch (undo_) {
            case Op::Stop:     undo_ = Op::Drain; break;
            case Op::Drain:    undo_ = Op::PowerOff; break;
            case Op::PowerOff: undo_ = Op::LedOff; break;
            case Op::LedOff:   undo_ = Op::Release; break;
            case Op::Release:  undo_ = Op::None; break;
            default:           busy_ = false; return false;
            }
        }
        if (undo_ == Op::None)
            route_ = {};
        busy_ = false;
        return id() == 0;
    }

public:
    explicit CameraSession(SessionOps ops, uint64_t previousId = 0)
        : ops_(ops), lastId_(previousId) {}
    CameraSession(const CameraSession &) = delete;
    CameraSession &operator=(const CameraSession &) = delete;

    uint64_t id() const { return route_.id; }
    uint64_t lastId() const { return lastId_; } // Preserve across backend rebuilds.
    bool streaming() const { return live_ && !cancelled_; }
    bool hasSample() const { return streaming() && seen_; }

    // Both confirmations are required initially. Neither event restarts a stream.
    void setAwake(bool value) { availability(awake_, value); }
    void setConnected(bool value) { availability(connected_, value); }

    // Zero means failure. A nonzero id() after failure requires stop(id()).
    uint64_t start(unsigned camera, SessionModule module) {
        if (busy_ || id() || !awake_ || !connected_ || !matches(camera, module) ||
            !ops_.perform || !ops_.emit || lastId_ == UINT64_MAX)
            return 0;
        route_ = {++lastId_, module, uint8_t(camera), uint8_t(camera ? 0 : 3)};
        busy_ = true;
        cancelled_ = false;
        if (check(Op::Allowed) && call(Op::Claim)) {
            undo_ = Op::Release;
            if (!cancelled_ && owned() && enable(Op::LedOn, Op::LedOff) &&
                safe() && enable(Op::PowerOn, Op::PowerOff) &&
                safe() && enable(Op::Start, Op::Stop) && safe()) {
                live_ = true;
                busy_ = false;
                return id();
            }
        }
        unwind();
        return 0;
    }

    // A nested stop requests cancellation. The outer operation owns teardown.
    bool stop(uint64_t token) {
        if (!token || token != id())
            return false;
        cancelled_ = true;
        if (busy_)
            return false;
        busy_ = true;
        return unwind();
    }

    bool poll(uint64_t token) {
        if (busy_ || !streaming() || token != id())
            return false;
        busy_ = true;
        if (!safe()) {
            unwind();
            return false;
        }
        busy_ = false;
        return true;
    }

    // Only verified, nonempty, completed buffers qualify. Use an extended
    // monotonically increasing frame number within a session, starting at any value.
    // The result reports delivery, it is never a permit to emit later.
    SessionSample complete(uint64_t token, uint64_t frame, bool valid) {
        if (!poll(token) || !valid || (seen_ && frame <= sequence_))
            return SessionSample::Drop;
        const auto result = seen_ ? SessionSample::Next : SessionSample::First;
        busy_ = true;
        if (!ops_.emit(ops_.context, route_, frame, result)) {
            unwind();
            return SessionSample::Drop;
        }
        sequence_ = frame;
        seen_ = true;
        if (cancelled_)
            unwind(); // The sink already accepted the sample before cancellation.
        else
            busy_ = false;
        return result;
    }
};

} // namespace gkcam
