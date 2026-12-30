// SPDX-License-Identifier: GPL-2.0-only
// See himax_pen_interleave.py. Synthetic clock, I/O, scheduling and extra tracks.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "HimaxFrame.h"
#include "GaokunTouchPointer.h"
#include "GaokunStylusPressure.h"
#include "Himax/GaokunHimaxFilter.h"
#include "sensor.inc"
static void interleave();
static void usbReport(const uint8_t *, unsigned);
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) { *ns = t; }
#include "pen_host.inc"

namespace usb {
using IOReturn = int;
constexpr int kIOReturnSuccess = 0;
static unsigned errors, rx0Pkts;
static unsigned get(unsigned x) { return x; }
static void bump(unsigned &x) { ++x; }
static IOLock binding, *bindingLock = &binding;
static void *gIf0Owner;
#include "disconnect.inc"
struct Buffer {
    uint8_t bytes[gkpen::maxBytes]{};
    void *getBytesNoCopy() { return bytes; }
};
struct Sink {
    int acceptedPackets = 0;
    bool isInactive() const { return false; }
    void frame(uint8_t *, unsigned, unsigned) { abort(); }
    void terminate() { abort(); }
};
struct Channel {
    Buffer buf{}, *rxBuf[1]{&buf};
    unsigned stopping = 0, armed = 0;
    bool rawPressureSeen = false, fail = false;
    Sink *stylus = nullptr; // use the independent raw IF0 path
    bool submitSlot(unsigned slot) { assert(!slot); ++armed; return !fail; }
#define bzero(p,n) std::memset(p,0,n)
#include "complete.inc"
#undef bzero
};
static Channel *pipe;
}

static void usbReport(const uint8_t *b, unsigned n) {
    auto &c = *usb::pipe;
    assert(n <= sizeof(c.buf.bytes));
    std::memcpy(c.buf.bytes, b, n);
    c.pressureComplete(0, 0, n);
}

namespace {
using namespace ego_pen;
enum End { Lift, Recover, Continue };
struct Touch {
    gaokun::Digitizer digitizer{};
    gaokun::TouchPointer pointer{};
    gaokun::touch_opt::StylusPalmFilter palmFilter{};
    gaokun::himax::TrackFilter filters[10]{};
    bool active = false, inFanWindow = false;
    const bool native = true;
    uint8_t last = 0;
    int receiverX = -1, peerX = 0;
    bool multi = false;
    unsigned mask = 0, lifts = 0;
    unsigned filterOn, reject = 0, failed = 0, seq = 0, downs = 0, ups = 0, phase = 0;
    int side;
    End end;
    bool late, down = false;
    uint64_t fresh = 0;
    void *hx = std::malloc(gk_hx_state_size());
    Touch(unsigned f, int s, End e, bool delayed) : filterOn(f), side(s), end(e), late(delayed) {
        assert(hx);
        gk_hx_begin(hx);
    }
    ~Touch() { std::free(hx); }
    bool send(const uint8_t *b, unsigned n) {
        if (multi) {
            assert(n == 61 && b[0] == 1);
            unsigned tips = 0, released = 0;
            for (unsigned i = 0; i < 10; ++i) {
                const auto *p = b + 1 + 6 * i;
                if (!p[1]) {
                    for (unsigned j = 0; j < 6; ++j) assert(!p[j]);
                    continue;
                }
                assert(i < 2 && p[1] == i + 1 && (p[0] == 4 || p[0] == 7));
                if (p[0] == 7) tips |= 1u << i;
                else released |= 1u << i;
            }
            if (reject) { --reject; ++failed; return false; }
            // Every vanished tip needs an explicit UP, exactly once.
            assert(released == (mask & ~tips));
            if (released == 3) ++lifts;
            mask = tips;
            return true;
        }
        assert(n == 61 && b[0] == 1 && b[2] == 1);
        for (unsigned i = 7; i < n; ++i) assert(!b[i]); // wrist never becomes a second tip
        assert(b[1] == 7 || b[1] == 15 || b[1] == 4);
        if (reject) { --reject; ++failed; return false; }
        receiverX = b[3] + 256 * b[4];
        if (b[1] == 4) { assert(down); down = false; ++ups; }
        else if (b[1] == 15) assert(down);
        else if (!down) { ++downs; down = true; }
        return true;
    }
#include "dispatch.inc"
    void route(const GkContact *track, int count) {
        flushRelease();
        auto *touch = this;
#include "route.inc"
    }
    void matrix(bool finger, int dx, int dy, bool held = false, bool wrist = false) {
        uint16_t frame[5132 / 2]{};
        sensor(frame, ++seq, finger, 740 + side * dx, 540 + dy);
        gTouch.scanStart = clockNs;
        gk_hx_set_interval(hx, fresh ? clockNs - fresh : 0);
        GkContact track[10]{};
        int count = gk_hx_decode(hx, frame, sizeof(frame), track);
        assert(count >= 0 && count <= 1 && gk_hx_held_only(hx) == held);
        if (count) assert(track[0].id == 1 && !track[0].palm);
        if (!held) fresh = count ? clockNs : 0;
        // The second track is injected AFTER HX. Use the actual worker pose,
        // keeping its ID stable through the withdrawal and fan expiry.
        if (wrist) {
            gaokun::touch_opt::StylusPalmState st{};
            palmSnapshot(st);
            assert(st.poseValid);
            track[count++] = {st.stylusX, st.stylusY, 10, false};
        }
        if (peerX) track[count++] = {peerX, 1300, 8, false};
        route(track, count);
        if (wrist) assert(palmFilter.slots[9].withdrawn);
    }
    void toggleFan() {
        // Another finger survives while the writer's hand is in the cone.
        // Disabling palm rejection must not turn a single miss into a DOWN.
        gaokun::touch_opt::StylusPalmState st{};
        palmSnapshot(st);
        assert(st.enabled && st.poseValid && st.sinceRangeMs < 800 && st.sinceTipMs >= 200);
        Touch stream(filterOn, side, end, late);
        stream.multi = true;
        stream.peerX = 2380;
        auto next = [&](bool finger, bool held = false) {
            clockNs += 8000000;
            stream.matrix(finger, side * (st.stylusX - 740), st.stylusY - 540, held);
        };
        next(false);
        next(true);
        next(true);
        assert(stream.mask == 1 && stream.palmFilter.slots[0].withdrawn);
        const auto saved = gCtrl.flags;
        gCtrl.flags &= ~kCtrlPalmReject;
        next(end == Continue, end != Continue);
        if (stream.mask != (end == Continue ? 3u : 1u)) {
            std::printf("FAIL fan toggle side=%d filter=%u late=%d end=%d mask=%u\n",
                        side, filterOn, late, int(end), stream.mask);
            ++failures;
        }
        next(end != Lift);
        assert(stream.mask == (end == Lift ? 1u : 3u));
        if (end != Lift) {
            next(false, true);
            assert(stream.mask == 3);
            next(false);
        }
        assert(stream.mask == 1);
        stream.peerX = 0;
        next(false);
        assert(!stream.mask && !stream.active && !stream.digitizer.delivery.retry);
        gCtrl.flags = saved;
    }
    void blockedPalm() {
        // A followed finger becomes a controller palm. The same physical
        // contact is still present after one missed scan. Do not let a
        // synthetic zero-count route unlock the controller's palm block.
        Touch stream(filterOn, side, end, late);
        auto next = [&](bool finger, bool held = false) {
            clockNs += 8000000;
            stream.matrix(finger, 0, 0, held);
        };
        next(false);
        next(true);
        next(true);
        assert(stream.down && stream.downs == 1);
        const GkContact palm{740, 540, 1, true};
        stream.route(&palm, 1);
        assert(!stream.down && stream.ups == 1 && stream.digitizer.router.blocked);
        next(false, true);
        assert(stream.digitizer.router.blocked && !stream.down);
        next(true);
        assert(stream.digitizer.router.blocked && !stream.down);
        next(false, true);
        next(false);
        assert(!stream.digitizer.router.blocked && stream.downs == 1);
        next(true);
        next(true);
        assert(stream.down && stream.downs == 2);
        next(false, true);
        next(false);
        assert(!stream.down && stream.ups == 2 && !stream.digitizer.delivery.retry);
    }
    void retryGap() {
        // The HID sink loses MOVE and its retry. The precautionary lift
        // either succeeds immediately or only on the next worker wake.
        constexpr uint64_t step = 8000000;
        multi = true;
        auto next = [&](bool finger, int dx, bool held = false) {
            clockNs += step;
            matrix(finger, dx, 60, held);
        };
        next(true, 192);
        next(true, 192);
        assert(mask == 1);
        peerX = 1900;
        next(true, 202);
        assert(mask == 3);
        const unsigned prior = failed;
        reject = late ? 3 : 2;
        peerX += 24;
        next(true, 212);
        assert(!reject && failed - prior == (late ? 3 : 2));
        assert(active && digitizer.recovering && digitizer.delivery.retry == late);
        assert(mask == (late ? 3u : 0u));
        peerX += 24;
        next(end == Continue, 222, end != Continue);
        assert(lifts == 1 && !digitizer.delivery.retry && !digitizer.recovering);
        // A fresh peer must keep its slot. No old DOWN for the missing ID.
        if (mask != (end == Continue ? 3u : 2u)) {
            std::printf("FAIL retry gap side=%d filter=%u late=%d end=%d mask=%u\n",
                        side, filterOn, late, int(end), mask);
            ++failures;
        }
        peerX += 24;
        next(end != Lift, 232);
        assert(mask == (end == Lift ? 2u : 3u));
        if (end != Lift) {
            // Once reaccepted, an isolated miss MUST bridge the same finger.
            peerX += 24;
            next(false, 0, true);
            assert(mask == 3);
            next(false, 0);
            assert(mask == 2);
        }
        peerX = 0;
        next(false, 0);
        assert(!mask && !active && lifts == 1 && !digitizer.delivery.retry);
        assert(pianotouch::nativeIdle(digitizer.router));
    }
    void tick() {
        constexpr uint64_t ms = 1000000;
        switch (++phase) {
        case 1:
            matrix(false, 0, 0);
            for (int i = 0; i <= 24; ++i) {
                clockNs += 8 * ms;
                matrix(i != 22, 8 * i, 0, i == 22);
                if (i) assert(down && downs == 1 && !ups);
            }
            clockNs += 8 * ms;
            matrix(true, 192, 12);
            assert(active && down && !gMcuPacked);
            break;
        case 2:
            assert(accepted == "D" && gLastTipDownTime == clockNs);
            reject = late ? 2 : 0;
            matrix(true, 192, 24, false, true);
            assert(!active && down == late && digitizer.delivery.retry == late);
            assert(failed == (late ? 2u : 0u));
            // A delayed old owner may neither refresh pressure nor clear the new owner.
            {
                usb::Channel old;
                old.buf.bytes[0] = 0x55;
                old.buf.bytes[10] = 12;
                const auto before = gMcuPacked;
                const auto serial = gSerial;
                old.pressureComplete(0, 0, 11);
                old.pressureComplete(0, 1, 0);
                assert(before == gMcuPacked && serial == gSerial && usb::penOnline);
            }
            usb::pipe->fail = late;
            break;
        case 3:
            assert(accepted == (late ? "D" : "D-") && attempts == "D-");
            assert(!gMcuPacked || !uint16_t(gMcuPacked));
            assert(usb::penOnline == !late);
            matrix(true, 192, 36, false, true);
            assert(!active && !down && ups == 1 && !digitizer.delivery.retry);
            break;
        case 4:
            assert(accepted == "D-" && !gDiag.inRange && !gDiag.touching);
            for (unsigned age = 16; age <= 184; age += 8) {
                clockNs = gLastTipDownTime + age * ms;
                matrix(true, 192, 48, false, true);
                assert(!active && !down);
            }
            clockNs = gLastTipDownTime + (late ? 199 : 192) * ms;
            matrix(true, 192, 48, false, true);
            assert(!active && !down && downs == 1);
            clockNs += 8 * ms;
            matrix(end == Continue, 192, 48, end != Continue, true);
            if (down != (end == Continue)) {
                std::printf("FAIL withdrawal boundary side=%d filter=%u late=%d end=%d downs=%u\n",
                            side, filterOn, late, int(end), downs);
                ++failures;
            }
            clockNs += 8 * ms;
            matrix(end != Lift, 192, 58, false, true);
            assert(down == (end != Lift));
            if (end != Lift) {
                clockNs += 8 * ms;
                matrix(false, 0, 0, true, true);
                assert(down);
                clockNs += 8 * ms;
                matrix(false, 0, 0, false, true);
            }
            assert(!down && !active && ups == downs);
            toggleFan();
            clockNs = gLastProximityTime + 800 * ms;
            matrix(false, 0, 0, false, true);
            assert(!down && !active);
            clockNs += 8 * ms;
            matrix(false, 0, 0);
            assert(!palmFilter.slots[9].active);
            if (filterOn && (filters[0].active || filters[9].active)) {
                std::printf("FAIL retained filter id1=%d id10=%d\n", filters[0].active, filters[9].active);
                ++failures;
            }
            // A recycled ID outside the fan must land on its own pixel.
            {
                gaokun::touch_opt::StylusPalmState st{};
                palmSnapshot(st);
                const GkContact reused{st.stylusX + 4, st.stylusY, 10, false};
                route(&reused, 1);
                assert(down);
                if (receiverX != reused.x * 32767 / 2559) {
                    std::printf("FAIL stale landing got=%d expected=%d\n", receiverX, reused.x * 32767 / 2559);
                    ++failures;
                }
                route(nullptr, 0);
                assert(!down);
            }
            clockNs += 8 * ms;
            matrix(true, 192, 48);
            assert(!down);
            clockNs += 8 * ms;
            matrix(true, 192, 48);
            assert(down);
            clockNs += 8 * ms;
            matrix(false, 0, 0, true);
            clockNs += 8 * ms;
            matrix(false, 0, 0);
            assert(!down && !active && ups == downs && !digitizer.delivery.retry);
            retryGap();
            blockedPalm();
            break;
        default: abort();
        }
    }
};
static Touch *touchRun;
}

static void interleave() { touchRun->tick(); }

int main() {
    using namespace ego_pen;
    for (int side : {-1, 1}) for (unsigned filter : {0u, 1u})
        for (bool late : {false, true}) for (End end : {Lift, Recover, Continue}) {
            usb::Channel channel;
            usb::pipe = &channel;
            usb::gIf0Owner = &channel;
            usb::penOnline = true;
            Touch touch(filter, side, end, late);
            touchRun = &touch;
            gLastTipDownTime = gLastProximityTime = 0;
            // Ring pressure is raw. HID interpolates LUT anchors 1510 and 1903 at 88/128.
            auto tip = sample(25, 600, FlatPressure | (late ? DuringRead : 0u), 0x11, 1780);
            tip.deltaMs = 8;
            check("turn", {{0}, tip,
                           {25, 0, InspectLeave | (late ? Reject : 0u), 8}, {0, -1, 0, 8}},
                  "D-", "D-", late ? "D--" : "D-");
            assert(touch.phase == 4 && channel.armed == 2 && channel.rawPressureSeen);
        }
    std::printf("pen/HX interleave cases=%u failures=%u\n", cases, failures);
    return failures ? 1 : 0;
}