// SPDX-License-Identifier: BSD-2-Clause-Patent
// clang++ -std=c++17 -Iboard/gaokun3/native tests/tdrag_taps.cpp -o taps
// Exercise the single-tip pointer through the actual seven-byte HID reports.
#include "GaokunTouchPointer.h"
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>

#ifdef NDEBUG
#error Run with assertions enabled
#endif

GaokunTouchStats gTouch{};

namespace {
constexpr int hidMax = 32767;
struct Report { int buttons, x, y; };

struct Replay {
    gaokun::TouchPointer pointer{};
    Report reports[16]{};
    unsigned count = 0, reject = 0;

    Replay() { pointer.configure(true); }
    void bridge(int x, int y, uint64_t ms, bool up = false) {
        const int id = 0;
        pointer.frame(up ? 0 : 1, &id, &x, &y, ms, false,
            [this](const uint8_t *b, unsigned n) {
                assert(n == 7 && b[0] <= 1 && !b[5] && !b[6] && count < 16);
                if (reject) { --reject; return false; }
                reports[count++] = {b[0], b[1] + 256*b[2], b[3] + 256*b[4]};
                return true;
            });
    }
    void panel(int x, int y, uint64_t ms) {
        bridge(gaokun::project(x, 2559, 30480), gaokun::project(y, 1599, 20320), ms);
    }
    void lift(uint64_t ms) { bridge(0, 0, ms, true); }
    void expect(unsigned i, int buttons, int x, int y) const {
        assert(i < count);
        const auto &r = reports[i];
        assert(r.buttons == buttons && r.x == x*hidMax/2559 && r.y == y*hidMax/1599);
    }
};

// The host's cursor mapping is unknown. Bound the error of the HID logical
// coordinate in panel pixels, relative to the input before rounding.
void residual(bool horizontal) {
    const int span = horizontal ? 2559 : 1599, maximum = horizontal ? 30479 : 20319;
    long long peak = 0;
    int previous = -1, spiPeak = 0;
    for (int code = 0; code <= maximum; ++code) {
        Replay r;
        int x, y;
        // Synthetic descriptor with bridge-sized axes, rotated as on I2C.
        gaokun::orient(3, horizontal ? 0 : maximum-code, horizontal ? code : 30479,
                       20319, 30479, x, y);
        r.bridge(x, y, 0);
        r.lift(8);
        assert(r.count == 3);
        const int hid = horizontal ? r.reports[1].x : r.reports[1].y;
        assert(hid >= previous && hid <= hidMax);
        previous = hid;
        const int pixel = (hid*span + hidMax/2)/hidMax;
        assert(2*std::abs(pixel*maximum - code*span) <= maximum);
        for (unsigned i = 0; i < 3; ++i)
            r.expect(i, i == 1, horizontal ? pixel : 2559, horizontal ? 1599 : pixel);
        const long long error = std::abs(1LL*hid*maximum - 1LL*code*hidMax)*span;
        assert(2*error <= 1LL*maximum*(hidMax + 2*span));
        if (error > peak) peak = error;
    }
    for (int px = 0; px <= span; ++px) {
        Replay r;
        const int x = horizontal ? px : 0, y = horizontal ? 0 : px;
        r.panel(x, y, 0);
        r.lift(8);
        assert(r.count == 3);
        for (unsigned i = 0; i < 3; ++i) r.expect(i, i == 1, x, y);
        const int hid = horizontal ? r.reports[1].x : r.reports[1].y;
        const int error = px*hidMax - hid*span;
        assert(0 <= error && error < span);
        if (error > spiPeak) spiPeak = error;
    }
    std::printf("%c max residual (px) SPI %.8f bridge %.8f\n", horizontal ? 'X' : 'Y',
                double(spiPeak)/hidMax, double(peak)/(maximum*hidMax));
}

void edgeTaps() {
    unsigned traces = 0;
    for (int sideX : {-1, 1}) for (int sideY : {-1, 1})
    for (int inset : {0, 1, 2, 3}) for (int axis : {0, 1, 2})
    for (int held : {319, 320, 321}) for (int distance = 0; distance <= 12; ++distance) {
        const int x = sideX > 0 ? inset : 2559-inset, y = sideY > 0 ? inset : 1599-inset;
        const int dx = axis == 1 ? 0 : sideX, dy = axis == 0 ? 0 : sideY;
        Replay r;
        r.panel(x, y, 0);
        r.expect(0, 0, x, y);
        r.expect(1, 1, x, y);
        unsigned sent = 2;
        // A one-pixel step every 24 ms, then rest at the final sample.
        for (int i = 1; i <= distance; ++i) {
            r.panel(x+i*dx, y+i*dy, 24*i);
            if (i >= 10) r.expect(sent++, 1, x+i*dx, y+i*dy);
            assert(r.count == sent);
        }
        r.panel(x+distance*dx, y+distance*dy, held-8);
        assert(r.count == sent);
        r.lift(held);
        const int end = distance >= 10 ? distance : 0;
        r.expect(sent++, 0, x+end*dx, y+end*dy);
        assert(r.count == sent && gTouch.heldMs == unsigned(held));

        // Same slot, two nearby clicks. The last click has just one scan.
        r.panel(x+dx, y+dy, held+8);
        assert(r.count == sent+2);
        r.panel(x+3*dx, y+3*dy, held+16);
        assert(r.count == sent+2);
        r.lift(held+24);
        assert(r.count == sent+3);
        r.panel(x, y, held+32);
        assert(r.count == sent+5);
        r.lift(held+40);
        for (int offset : {1, 0}) for (int button : {0, 1, 0})
            r.expect(sent++, button, x+offset*dx, y+offset*dy);
        assert(r.count == sent && !r.pointer.waitingForLift());
        ++traces;
    }
    std::printf("PASS %u edge sequences, each with two rapid re-taps\n", traces);
}

void tapThenFineDrag() {
    // Leave a nine-pixel run, rest, and re-use the slot one scan after UP.
    // Using the previous contact's last movement time would discard the new
    // stroke's first step, so it would lift without ever reaching ten pixels.
    unsigned traces = 0;
    for (uint64_t base : {0ULL, (1ULL << 32)-150})
    for (int stride : {1, 2}) for (int sign : {-1, 1}) for (bool horizontal : {false, true}) {
        Replay r;
        const int x = sign > 0 ? 1 : 2558, y = sign > 0 ? 1 : 1598;
        const int dx = horizontal ? sign : 0, dy = horizontal ? 0 : sign;
        auto ms = [base](int tick) { return base + tick*1000/120; };
        auto step = [&](int i, int tick) { r.panel(x+i*dx, y+i*dy, ms(tick)); };
        for (int tick = 0; tick <= 15; ++tick) step(tick < 9 ? tick : 9, tick);
        assert(r.count == 2);
        r.expect(0, 0, x, y);
        r.expect(1, 1, x, y);
        r.lift(ms(16));
        assert(r.count == 3);
        r.expect(2, 0, x, y);

        step(0, 17);
        assert(r.count == 5);
        r.expect(3, 0, x, y);
        r.expect(4, 1, x, y);
        for (int i = 1; i < 10; ++i) {
            step(i, 17+i*stride);
            assert(r.count == 5);
        }
        step(10, 17+10*stride);
        assert(r.count == 6 && "second stroke must move on pixel ten");
        r.expect(5, 1, x+10*dx, y+10*dy);
        r.lift(ms(18+10*stride));
        assert(r.count == 7 && !r.pointer.waitingForLift());
        r.expect(6, 0, x+10*dx, y+10*dy);
        ++traces;
    }
    std::printf("PASS %u tap-to-drag traces at 120/60 Hz, including 2^32 ms crossing\n", traces);
}

void pauseBoundary() {
    // Place the tenth pixel itself on either side of 320 ms. Only the gap
    // between movements should matter, even on a long, very slow stroke.
    for (int when : {319, 320, 321}) for (int gap : {0, 1, 69, 70, 71}) {
        Replay r;
        for (int i = 0; i <= 9; ++i)
            r.panel(2559-i, 1599, i*(when-gap)/9);
        assert(r.count == 2);
        r.panel(2549, 1599, when);
        r.lift(when+8);
        if (gap && gap < 70) {
            assert(r.count == 4);
            r.expect(2, 1, 2549, 1599);
            r.expect(3, 0, 2549, 1599);
        } else {
            assert(r.count == 3);
            r.expect(2, 0, 2559, 1599);
        }
    }
}

void queuedLift() {
    // Reject UP and its immediate retry. A new landing must drain that
    // release at the previous position before sending the next button down.
    Replay r;
    for (int i = 0; i <= 10; ++i) r.panel(i, 1599, i*1000/120);
    r.reject = 2;
    r.lift(92);
    assert(!r.reject && r.count == 3);
    r.expect(2, 1, 10, 1599);
    r.panel(1, 1598, 100);
    assert(r.count == 6);
    r.lift(108);
    assert(r.count == 7);
    r.expect(3, 0, 10, 1599);
    r.expect(4, 0, 1, 1598);
    r.expect(5, 1, 1, 1598);
    r.expect(6, 0, 1, 1598);
}
} // namespace

int main() {
    residual(true);
    residual(false);
    edgeTaps();
    tapThenFineDrag();
    pauseBoundary();
    queuedLift();
    std::puts("PASS gaps 0/1/69/70/71 ms at 319/320/321 ms and queued lift");
}
