// SPDX-License-Identifier: GPL-2.0-only
// Full sensor matrices -> real HX solver -> native router -> delivery callback.
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include "HimaxFrame.h"

// Only the unused bindPanel() needs IOKit declarations.
struct OSString { const char *getCStringNoCopy(); void release(); };
struct IOService {
    static IOService *serviceMatching(const char *), *getMatchingServices(IOService *);
    IOService *getNextObject();
    OSString *copyProperty(const char *);
    bool setProperty(const char *, OSString *);
    void release();
};
#define OSDynamicCast(T,p) static_cast<T *>(p)
#define OSSafeReleaseNULL(p) do { if (p) (p)->release(); (p)=nullptr; } while (0)
#include "GaokunDigitizer.h"

GaokunTouchStats gTouch{};

// Noise-free version of the two-dimensional footprint in himax_tablet.c.
static void sensor(uint16_t *frame, unsigned seq, bool finger, double x, double y) {
    constexpr int fw = 2 + 40 * 60;
    const double cx = (2559.5 - x) * 60 / 2560, cy = (1599.5 - y) * 40 / 1600;
    frame[0] = 0xa55a;
    frame[fw + 9] = uint16_t(seq);
    frame[fw + 54] = finger ? 0 : 255;
    frame[fw + 55] = 255;
    for (int r = 0; r < 40; ++r) {
        for (int c = 0; c < 60; ++c) {
            double dx = (c + .5 - cx) / .78, dy = (r + .5 - cy) / .83;
            double d2 = dx * dx + dy * dy;
            frame[2 + r * 60 + c] = uint16_t(0x7ffe + (finger && d2 < 25 ? 4300 * exp(-.5 * d2) + .5 : 0));
        }
    }
    for (int i = 2; i < fw + 128; ++i) frame[1] -= frame[i];
}

struct Point {
    int x, y;
    bool operator==(Point p) const { return x == p.x && y == p.y; }
};

enum Sample { Idle, Debounce, Fresh, Miss, Lift };
enum Path { Fixed60, Fixed120, MixedGap, Backpressure, WorkerFlush, SubmitFlush };

#define CHECK(expr) do { if (!(expr)) { \
    fprintf(stderr, "path=%d direction=%d scan=%u line=%d failed %s\n", \
            path, direction, seq, __LINE__, #expr); exit(1); } } while (0)

struct Replay {
    Path path;
    int direction;
    void *hx = malloc(gk_hx_state_size());
    gaokun::Digitizer digitizer{};
    uint64_t now = 0, lastFresh = 0;
    unsigned seq = 0, repeats = 0, accepted = 0, downs = 0, ups = 0;
    bool touching = false, pendingLift = false;
    Point previous{}, received{};

    // Decode independently of PianoTouch's screenScale, screenReport and le16.
    void packet(const uint8_t *b, unsigned len, bool tip, Point expected, bool accept) {
        CHECK(len == 61 && b[0] == 1 && b[1] == (tip ? 7 : 4) && b[2] == 1);
        for (unsigned i = 7; i < len; ++i) CHECK(b[i] == 0);
        const int x = b[3] + 256 * b[4], y = b[5] + 256 * b[6];
        CHECK(x == expected.x * 32767 / 2559 && y == expected.y * 32767 / 1599);
        if (!accept) return;
        ++accepted;
        if (!tip) {
            CHECK(touching);
            ++ups;
        } else if (!touching) ++downs;
        touching = tip;
        received = {(x * 2559 + 16383) / 32767, (y * 1599 + 16383) / 32767};
    }

    unsigned scan(unsigned us, Sample kind, double x = 0, double y = 0, bool fail = false) {
        uint16_t frame[5132 / 2]{};
        sensor(frame, ++seq, kind == Fresh || kind == Debounce, x, y);
        now += us;
        const unsigned hz = gk_hx_set_interval(hx, lastFresh ? (now - lastFresh) * 1000 : 0);
        GkContact c[10]{};
        const int n = gk_hx_decode(hx, frame, sizeof(frame), c);
        CHECK(n == int(kind == Fresh || kind == Miss));
        CHECK(gk_hx_held_only(hx) == (kind == Miss));
        if (kind != Miss) lastFresh = n ? now : 0;
        if (kind == Idle || kind == Debounce) {
            CHECK(!touching && gk_hx_starting(hx) == (kind == Debounce));
            return hz;
        }
        const auto &p = c[0];
        Point current = n ? Point{p.x, p.y} : previous;
        if (n) {
            CHECK(p.id == 1 && !p.palm && p.x >= 0 && p.x < 2560 && p.y >= 0 && p.y < 1600);
            if (kind == Miss) CHECK(current == previous);
        }
        // Predict dispatch from the last decoded point, independently of router state.
        repeats = n && touching && !pendingLift && current == previous ? (repeats + 1) % 8 : 0;
        // After a failed refresh, the emergency lift already accounts for
        // the receiver's UP, whether flushed earlier or by this submission.
        const bool send = n ? repeats == 0 : touching && !pendingLift;
        unsigned calls = 0;
        pianotouch::NativeContact contact{uint8_t(p.id), p.palm, p.x, p.y, p.x, p.y};
        digitizer.update(&contact, unsigned(n), false, [&](const uint8_t *b, unsigned len) {
            ++calls;
            if (fail) {
                // Reject MOVE or refresh, its retry and the emergency lift.
                // Only accepted bytes may change receiver state.
                packet(b, len, calls <= 2, current, false);
                return false;
            }
            if (pendingLift && calls == 1) packet(b, len, false, previous, true);
            else packet(b, len, n != 0, current, true);
            return true;
        });
        CHECK(calls == (fail ? 3u : unsigned(send) + unsigned(pendingLift)));
        CHECK(digitizer.delivery.retry == fail && digitizer.recovering == fail);
        CHECK(touching == bool(n) && received == (fail ? previous : current));
        pendingLift = fail;
        previous = current;
        return hz;
    }

    void releaseOnRefresh() {
        CHECK(hx);
        gk_hx_begin(hx);
        constexpr int x = 1130, y = 720;
        constexpr unsigned dt = 8333;
        scan(dt, Idle);
        scan(dt, Debounce, x, y);
        scan(dt, Fresh, x, y);
        const Point down = received;
        for (int i = 0; i < 7; ++i) scan(dt, Fresh, x, y);
        CHECK(accepted == 1 && repeats == 7 && touching);

        // The first empty matrix still holds the tip. It lands exactly on
        // the eighth unchanged position, so the attempted refresh can fail.
        CHECK(scan(dt, Miss, 0, 0, true) == 120);
        CHECK(accepted == 1 && pendingLift && touching && received == down);
        const bool drain = path == WorkerFlush;
        unsigned calls = 0;
        CHECK(digitizer.delivery.flush([&](const uint8_t *b) {
            ++calls;
            packet(b, pianotouch::kScreenReportBytes, false, down, drain);
            return drain;
        }) == drain);
        CHECK(calls == 1 && touching == !drain && digitizer.delivery.retry == !drain);
        pendingLift = !drain;

        // The next empty matrix ends the real track. The precautionary UP
        // either reached the receiver already or must be drained by submit.
        CHECK(scan(dt, Lift) == 60);
        CHECK(accepted == 2 && downs == 1 && ups == 1 && !touching);
        CHECK(digitizer.router.reports == 2 && pianotouch::nativeIdle(digitizer.router));
        for (const auto &slot : digitizer.delivery.slots) CHECK(!slot.contact);
        CHECK(digitizer.delivery.flush([](const uint8_t *) { return false; }));

        // A new contact at precisely the same pixel must still produce DOWN.
        scan(dt, Debounce, x, y);
        CHECK(scan(dt, Fresh, x, y) == 0 && received == down);
        CHECK(accepted == 3 && downs == 2 && touching);
        scan(dt, Miss);
        scan(dt, Lift);
        scan(dt, Idle);
        CHECK(accepted == 4 && ups == 2 && !touching && gk_hx_frame_quiet(hx));
        CHECK(digitizer.router.downs == 2 && digitizer.router.ups == 2 && !digitizer.router.cancels);
        printf("PASS held-refresh %s reports=%u down/up=%u/%u\n",
               drain ? "worker-flush" : "submit-flush", accepted, downs, ups);
        free(hx);
    }

    void run() {
        CHECK(hx);
        gk_hx_begin(hx);
        constexpr int x0 = 1130, y0 = 720;
        const unsigned initial = path == Fixed60 ? 16667 : 8333;
        scan(initial, Idle);
        scan(initial, Debounce, x0, y0);
        CHECK(scan(initial, Fresh, x0, y0) == 0);
        CHECK(accepted == 1 && downs == 1 && abs(received.x - x0) <= 2 && abs(received.y - y0) <= 2);
        for (unsigned i = 1; i <= 16; ++i) {
            scan(initial, Fresh, x0, y0);
            CHECK(accepted == 1 + i / 8);
        }

        unsigned elapsed = 0, moving = 0, stalls = 0, reverse = 0;
        double worst = 0;
        for (int i = 1; i <= 54; ++i) {
            const bool mixed = path == MixedGap || path == Backpressure;
            const bool slow = path == Fixed60 || (mixed && (i / 5) % 2);
            const unsigned dt = slow ? 16667 : 8333;
            elapsed += dt;
            // No matrix or route call for a dropped read. The next 60 Hz
            // sample must span both periods and reach HID on that scan.
            if (mixed && i == 17) continue;
            const bool afterDrop = mixed && i == 18;
            const double dx = direction * 480.0 * elapsed / 1e6;
            const double x = x0 + dx, y = y0 + dx / 2;
            const Point before = received;
            // A valid empty matrix at the rate switch retains one scan.
            if (mixed && i == 24) {
                CHECK(scan(dt, Miss) == 120 && received == before);
                continue;
            }
            const bool fail = path == Backpressure && i == 36;
            const unsigned hz = scan(afterDrop ? 2 * dt : dt, Fresh, x, y, fail);
            CHECK(hz == (afterDrop ? 30u : mixed && i == 25 ? 40u : slow ? 60u : 120u));
            if (fail) continue;
            const double error = hypot(received.x - x, received.y - y);
            if (afterDrop || (mixed && i == 25)) CHECK(error <= 10 && received.x != before.x);
            if (i <= 6) continue; // Allow initial tap anchoring.
            ++moving;
            if (received == before) ++stalls;
            if ((received.x - before.x) * direction < 0) ++reverse;
            if (error > worst) worst = error;
        }
        CHECK(moving == (path == Backpressure ? 45u : path == MixedGap ? 46u : 48u));
        CHECK(!stalls && !reverse && worst <= 10);
        scan(initial, Miss);
        scan(initial, Lift);
        for (int i = 0; i < 8; ++i) scan(initial, Idle);
        CHECK(gk_hx_frame_quiet(hx) && pianotouch::nativeIdle(digitizer.router));
        CHECK(digitizer.router.downs == 1 && digitizer.router.ups == 1 && !digitizer.router.cancels);
        CHECK(downs == 1u + (path == Backpressure) && ups == downs && !touching);
        const char *names[] = {"60Hz", "120Hz", "mixed-gap", "mixed-gap-retry"};
        printf("PASS %s direction=%d reports=%u down/up=%u/%u moving=%u stalls=%u reverse=%u max_px=%.2f\n",
               names[path], direction, accepted, downs, ups, moving, stalls, reverse, worst);
        free(hx);
    }
};

int main() {
    const Path paths[] = {Fixed60, Fixed120, MixedGap, Backpressure};
    for (Path path : paths)
        for (int direction = -1; direction <= 1; direction += 2)
            Replay{path, direction}.run();
    Replay{WorkerFlush, 0}.releaseOnRefresh();
    Replay{SubmitFlush, 0}.releaseOnRefresh();
}
