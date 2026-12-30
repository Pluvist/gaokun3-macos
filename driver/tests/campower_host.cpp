// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "../board/gaokun3/native/Camera/CameraSession.h"

#include <algorithm>
#include <cassert>
#include <cstdio>
#include <string>

using namespace gkcam;
using M = SessionModule;
using Op = SessionOp;
using Sample = SessionSample;

// Lowercase operations are acquisition or validation, uppercase are teardown.
static const std::string opening = "acaolaoipaoisaoi";
static const std::string closing = "SDPLR";
static unsigned startupCases, deliveryCases, orderCases, deliveries;

// Every synchronous callback probes the session recursively. A second
// backend entry before this one returns would corrupt the teardown cursor.
struct Entry {
    bool &inside;
    explicit Entry(bool &flag) : inside(flag) { assert(!inside); inside = true; }
    ~Entry() { inside = false; }
};

struct Backend {
    CameraSession session;
    std::string trace;
    M detected = M::Hi846;
    uint64_t owner = 0;
    size_t failAt = std::string::npos, cancelAt = std::string::npos;
    size_t sleepAt = std::string::npos, disconnectAt = std::string::npos;
    char blocked = 0;
    bool consent = true, lease = true, lit = false, powered = false, dma = false;
    bool buffers = false, awake = false, connected = false, inside = false;
    unsigned emitFault = 0, attempts = 0, accepted = 0;
    uint64_t acceptedId = 0, lastFrame = 0;

    explicit Backend(uint64_t previous = 0, bool ready = true)
        : session({this, perform, emit}, previous) {
        if (ready) { wake(true); link(true); }
    }
    void wake(bool v) { awake = v; session.setAwake(v); }
    void link(bool v) { connected = v; session.setConnected(v); }

    void inject(unsigned fault, size_t i) {
        size_t *at[] = {&failAt, &cancelAt, &sleepAt, &disconnectAt};
        *at[fault] = i;
    }

    bool readyToDeliver(const SessionRoute &r) const {
        return awake && connected && consent && lease && lit && powered && dma &&
               owner == r.id && detected == r.module && session.streaming();
    }

    static bool emit(void *ctx, const SessionRoute &r, uint64_t frame, Sample kind) {
        auto &b = *static_cast<Backend *>(ctx);
        Entry guard(b.inside);
        ++b.attempts;
        assert(b.readyToDeliver(r) && r.id == b.session.id());
        assert(b.trace.size() >= 3 && b.trace.substr(b.trace.size() - 3) == "aoi");
        assert(!b.session.poll(r.id) && !b.session.start(0, M::Hi846));
        assert(b.session.complete(r.id, frame, true) == Sample::Drop);
        // Simulate loss precisely at the sink's synchronous commit boundary.
        if (b.emitFault == 1) return false;
        if (b.emitFault == 2) b.wake(false);
        if (b.emitFault == 3) b.link(false);
        if (b.emitFault == 4) b.consent = false;
        if (b.emitFault == 5) b.lease = false;
        if (b.emitFault == 6) b.lit = false;
        if (!b.readyToDeliver(r)) return false;
        assert(kind == (r.id == b.acceptedId ? Sample::Next : Sample::First));
        assert(r.id != b.acceptedId || frame > b.lastFrame);
        b.acceptedId = r.id;
        b.lastFrame = frame;
        ++b.accepted;
        ++deliveries;
        if (b.emitFault == 7) assert(!b.session.stop(r.id)); // After commit.
        return true;
    }

    static bool perform(void *ctx, const SessionRoute &r, Op op) {
        auto &b = *static_cast<Backend *>(ctx);
        Entry guard(b.inside);
        const size_t n = b.trace.size();
        const char code = "acolipsSDPLR?"[static_cast<unsigned>(op)];
        b.trace += code;
        assert(r.id && r.id == b.session.id());
        assert(r.camera == unsigned(r.module == M::Ov13b10 || r.module == M::S5k3l6));
        assert((r.camera == 0 && r.phy == 3) || (r.camera == 1 && r.phy == 0));
        assert(!b.owner || b.owner == r.id);
        if (n == b.sleepAt) b.wake(false);
        if (n == b.disconnectAt) b.link(false);
        if (n == b.cancelAt || (op >= Op::Stop && op <= Op::Release)) {
            assert(!b.session.stop(r.id));
            assert(!b.session.streaming());
        }
        // Synchronous requests during transitions cannot reenter or publish.
        assert(!b.session.start(1, M::Ov13b10));
        assert(b.session.complete(r.id, 0, true) == Sample::Drop);
        const bool ok = n != b.failAt && b.blocked != code;
        if (op == Op::Allowed)
            return ok && b.consent && r.module == b.detected;
        if (op == Op::Claim) {
            assert(!b.owner);
            if (ok) b.owner = r.id;
            return ok;
        }
        assert(b.owner == r.id);
        // Activation may have side effects even when the acknowledgment fails.
        switch (op) {
        case Op::Owned: return ok && b.lease;
        case Op::LedOn: b.lit = true; return ok;
        case Op::LedLit: return ok && b.lit;
        case Op::PowerOn: assert(b.lit); b.powered = true; return ok;
        case Op::Start:
            assert(b.lit && b.powered && b.lease && b.consent);
            b.dma = b.buffers = true;
            return ok;
        default: break;
        }
        assert(!b.session.streaming() && !b.session.hasSample());
        if (!ok) return false;
        switch (op) {
        case Op::Stop:     b.dma = false; break;
        case Op::Drain:    assert(!b.dma); b.buffers = false; break;
        case Op::PowerOff: assert(!b.buffers); b.powered = false; break;
        case Op::LedOff:   assert(!b.powered); b.lit = false; break;
        case Op::Release:  assert(!b.lit && !b.powered); b.owner = 0; break;
        default: assert(false);
        }
        return true;
    }

    void idle() const {
        assert(!session.id() && !session.streaming() && !session.hasSample());
        assert(!owner && !lit && !powered && !dma && !buffers);
    }
};

static void routes() {
    Backend b;
    auto &s = b.session;
    CameraSession absent({});
    absent.setAwake(true);
    absent.setConnected(true);
    assert(!absent.start(0, M::Hi846));
    CameraSession noSink({&b, Backend::perform});
    noSink.setAwake(true);
    noSink.setConnected(true);
    assert(!noSink.start(0, M::Hi846));
    Backend cold(0, false);
    assert(!cold.session.start(0, M::Hi846));
    cold.wake(true);
    assert(!cold.session.start(0, M::Hi846));
    cold.wake(false);
    cold.link(true);
    assert(!cold.session.start(0, M::Hi846) && cold.trace.empty());
    assert(!s.start(0, M::None) && !s.start(1, M::None));
    assert(!s.start(0, M(255)) && !s.start(256, M::Hi846));
    assert(!s.start(0, M::Ov13b10) && !s.start(1, M::S5k4h7));
    assert(b.trace.empty());
    b.detected = M::Ov13b10;
    assert(!s.start(0, M::Hi846) && b.trace == "a");
    b.idle();
    uint64_t old = 0;
    for (M m : {M::Hi846, M::S5k4h7, M::Ov13b10, M::S5k3l6}) {
        b.trace.clear();
        b.detected = m;
        const unsigned camera = m == M::Hi846 || m == M::S5k4h7 ? 0 : 1;
        const auto id = s.start(camera, m);
        assert(id > old && s.id() == id && s.streaming() && !s.hasSample());
        assert(!s.start(camera, m) && !s.start(1 - camera, camera ? M::Hi846 : M::Ov13b10));
        assert(!s.stop(old) && !s.poll(old) && s.complete(old, 5, true) == Sample::Drop);
        assert(b.trace == opening);
        assert(s.complete(id, 100, false) == Sample::Drop && !s.hasSample());
        assert(s.complete(id, 0, true) == Sample::First && s.hasSample());
        assert(s.complete(id, 0, true) == Sample::Drop);
        assert(s.complete(id, 2, true) == Sample::Next);
        assert(s.complete(id, 1, true) == Sample::Drop);
        assert(s.stop(id) && !s.stop(id) && s.complete(id, 3, true) == Sample::Drop);
        assert(b.trace == opening + "aoiaoiaoiaoiaoi" + closing);
        b.idle();
        old = id;
    }
    b.consent = false;
    assert(!s.start(1, M::S5k3l6) && s.lastId() > old);
    Backend rebuilt(s.lastId());
    const auto fresh = rebuilt.session.start(0, M::Hi846);
    assert(fresh > s.lastId() && rebuilt.session.complete(old, 1, true) == Sample::Drop);
    assert(rebuilt.session.stop(fresh));
    Backend last(UINT64_MAX - 1);
    assert(last.session.start(0, M::Hi846) == UINT64_MAX);
    assert(last.session.stop(UINT64_MAX));
    assert(!last.session.start(0, M::Hi846) && last.trace == opening + closing);
}

static void interrupted() {
    for (unsigned fault = 0; fault < 4; ++fault) {
        for (size_t i = 0; i < opening.size(); ++i) {
            const std::string tail = i < 1 || (i == 1 && fault == 0) ? "" :
                                     i < 4 ? "R" : i < 8 ? "LR" : i < 12 ? "PLR" : "SDPLR";
            for (size_t j = 0; j <= tail.size(); ++j) {
                Backend b;
                b.inject(fault, i);
                const bool stuck = j < tail.size();
                if (stuck) b.blocked = tail[j];
                assert(!b.session.start(0, M::Hi846));
                assert(b.trace == opening.substr(0, i + 1) + tail.substr(0, j + 1));
                assert(!b.attempts && !b.session.hasSample());
                if (stuck) {
                    assert(b.session.id() == 1 && !b.session.streaming());
                    assert(b.session.complete(1, 9, true) == Sample::Drop);
                    assert(!b.session.start(1, M::Ov13b10));
                    b.blocked = 0;
                    assert(b.session.stop(1));
                    assert(b.trace == opening.substr(0, i + 1) + tail.substr(0, j + 1) + tail.substr(j));
                }
                b.idle();
                if (fault >= 2) assert(!b.session.start(0, M::Hi846));
                b.wake(true);
                b.link(true);
                const auto id = b.session.start(0, M::Hi846);
                assert(id == 2 && b.session.stop(id));
                ++startupCases;
            }
        }
    }
    for (size_t i = 0; i < closing.size(); ++i) {
        Backend b;
        const auto id = b.session.start(0, M::Hi846);
        b.blocked = closing[i];
        b.cancelAt = b.trace.size() + i;
        assert(!b.session.stop(id));
        assert(!b.session.streaming() && b.session.id() == id && b.owner == id);
        assert(!b.session.start(1, M::S5k3l6));
        assert(b.session.complete(id, 7, true) == Sample::Drop);
        assert(!b.session.stop(id));
        b.blocked = 0;
        assert(b.session.stop(id));
        assert(b.trace == opening + closing.substr(0, i + 1) + closing[i] + closing.substr(i));
        b.idle();
    }
    Backend b;
    b.failAt = opening.find('s');
    b.blocked = 'S';
    assert(!b.session.start(0, M::Hi846));
    assert(b.dma && b.lit && b.powered && b.session.id() == 1);
    b.blocked = 0;
    assert(b.session.stop(1));
    b.idle();
}

static void revoked() {
    for (unsigned cause = 0; cause < 4; ++cause) {
        Backend b;
        auto &s = b.session;
        const auto id = s.start(0, M::Hi846);
        if (cause == 0) b.consent = false;
        if (cause == 1) b.lease = false;
        if (cause == 2) b.lit = false;
        if (cause == 3) b.cancelAt = b.trace.size() + 2;
        if (cause == 2) assert(!s.poll(id)); // Loss without a frame interrupt.
        else assert(s.complete(id, 1, true) == Sample::Drop);
        assert(b.trace == opening + (cause == 0 ? "a" : cause == 1 ? "ao" : "aoi") + closing);
        b.idle();
    }
    Backend b;
    const auto id = b.session.start(0, M::Hi846);
    assert(b.session.complete(id, 7, true) == Sample::First);
    b.lit = false;
    b.blocked = 'S';
    assert(b.session.complete(id, 8, true) == Sample::Drop);
    assert(!b.session.hasSample() && b.owner == id && b.powered && b.dma);
    b.lit = true;
    assert(!b.session.poll(id) && b.session.complete(id, 9, true) == Sample::Drop);
    b.blocked = 0;
    assert(b.session.stop(id));
    b.idle();
}

// Cross every admission fault with each failing teardown step, on both
// the first buffer and a later one. A blocked close must remain retryable.
static void deliveryFaults() {
    for (unsigned prior : {0u, 1u}) {
        for (unsigned fault = 0; fault < 19; ++fault) {
            for (size_t j = 0; j <= closing.size(); ++j) {
                Backend b;
                auto &s = b.session;
                const auto id = s.start(0, M::Hi846);
                if (prior) assert(s.complete(id, 0, true) == Sample::First);
                const auto prefix = b.trace;
                if (fault < 12) b.inject(fault / 3, prefix.size() + fault % 3);
                else b.emitFault = fault - 11;
                if (j < closing.size()) b.blocked = closing[j];
                const bool committed = b.emitFault == 7;
                const auto expected = committed ? (prior ? Sample::Next : Sample::First) : Sample::Drop;
                assert(s.complete(id, 1, true) == expected);
                assert(b.attempts == prior + (fault >= 12) && b.accepted == prior + committed);
                assert(!s.streaming() && !s.hasSample());
                const auto checks = std::string("aoi").substr(0, fault < 12 ? fault % 3 + 1 : 3);
                assert(b.trace == prefix + checks + closing.substr(0, j + 1));
                assert(s.complete(id, 2, true) == Sample::Drop);
                if (b.blocked) {
                    assert(!s.start(0, M::Hi846) && !s.stop(id));
                    b.blocked = 0;
                    assert(s.stop(id));
                    assert(b.trace == prefix + checks + closing.substr(0, j + 1) +
                                      closing[j] + closing.substr(j));
                }
                b.idle();
                ++deliveryCases;
            }
        }
    }
}

static void eventOrders() {
    // Sleep, disconnect, wake, reconnect, and two distinct queued completions.
    unsigned order[] = {0, 1, 2, 3, 4, 5};
    do {
        for (size_t j = 0; j <= closing.size(); ++j) {
            Backend b;
            auto &s = b.session;
            const auto id = s.start(0, M::Hi846);
            if (j < closing.size()) b.blocked = closing[j];
            unsigned highest = 0, count = 0;
            bool live = true;
            std::string expected = opening;
            for (unsigned op : order) {
                if (op < 2 && live) {
                    live = false;
                    expected += closing.substr(0, j + 1);
                }
                if (op == 0) b.wake(false);
                if (op == 1) b.link(false);
                if (op == 2) b.wake(true);
                if (op == 3) b.link(true);
                if (op >= 4) {
                    const unsigned frame = op - 3;
                    Sample result = Sample::Drop;
                    if (live) {
                        expected += "aoi";
                        if (frame > highest) {
                            highest = frame;
                            result = count++ ? Sample::Next : Sample::First;
                        }
                    }
                    assert(s.complete(id, frame, true) == result);
                }
                assert(b.trace == expected && s.streaming() == live);
                assert(b.accepted == count && b.attempts == count);
                if (!b.awake || !b.connected || s.id()) assert(!s.start(0, M::Hi846));
            }
            if (b.blocked) {
                assert(s.id() == id && !s.streaming());
                b.blocked = 0;
                assert(s.stop(id) && b.trace == expected + closing.substr(j));
            }
            b.idle();
            b.link(true);
            b.wake(true);
            b.detected = M::S5k3l6;
            const auto next = s.start(1, b.detected);
            assert(next > id && s.complete(id, UINT64_MAX, true) == Sample::Drop);
            assert(!s.stop(id) && s.complete(next, 0, true) == Sample::First);
            assert(s.stop(next));
            b.idle();
            ++orderCases;
        }
    } while (std::next_permutation(order, order + 6));
}

int main() {
    routes();
    interrupted();
    revoked();
    deliveryFaults();
    eventOrders();
    std::printf("CAMPOWER PASS: 4 modules, %u startup cases, %u delivery faults, "
                "%u event orders x cleanup, %u verified deliveries\n",
                startupCases, deliveryCases, orderCases, deliveries);
}
