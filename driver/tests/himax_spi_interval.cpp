// SPDX-License-Identifier: GPL-2.0-only
// Run with himax_spi_interval.py. Synthetic wire data and a deterministic clock.
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include "GaokunSpi.h"
#include "GaokunTouchStats.h"
#include "GaokunTouchIrq.h"
#include "GaokunGeniFrame.h"
#include "GaokunSpiRetry.h"
extern "C" {
#include "hx-algo.h"
}

GaokunTouchStats gTouch{};
namespace gaokun {
static touch_irq::IrqState gTouchIrq{};
static hx_algo solver;
static GkContact contacts[10];
static uint64_t now, duration;
static bool ioError, midEdge;
static constexpr unsigned irq = 175;
static struct Bus {
    bool useGeni = true, timedFilter = true, singleScan = true, claimed = true;
    bool chunked, irqLatch, hasLastHash, lastFrameIdle;
    bool desktopDrag = false;
    unsigned seenIrqSeq, dupeStreak, dev, level = 1;
    uint64_t lastContact, lastFrameHash;
    uint16_t wire[geni_frame::wireBytes / 2];
    void *solver = &gaokun::solver;
    GeniFrameMeta frameMeta;
    unsigned &at(unsigned, unsigned) { return level; }
    int readTrunks() { abort(); }
} bus{};
static void edge() {
    auto noop = [] {};
    auto result = touch_irq::handlePrimaryIrq(gTouchIrq, [] { return 1u; }, noop, noop, noop, noop);
    assert(result == touch_irq::IrqOutcome::kValidEdge);
}
static void syncTouchIrqStats() {}
static uint64_t mach_absolute_time() { return now; }
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) { *ns = t; }
static int himax_read_frame(unsigned *, uint8_t *) {
    if (midEdge) edge();
    now += duration;
    return ioError;
}
static void IOSleep(unsigned) { abort(); }
#include "spi.inc"

static constexpr uint64_t tick = 8333333;
static uint64_t start;
static unsigned serial;
static void frame(int x, bool peer = false, bool hint = false, int peerStrength = 1800) {
    auto &w = bus.wire;
    memset(w, 0, sizeof(w));
    w[0] = 0xa55a;
    constexpr int fw = 2 + HX_PIXELS;
    for (int i = 2; i < fw; ++i) w[i] = 0x7ffe;
    auto spot = [&](int col, int row, int strength) {
        for (int j = 0; j < 4; ++j)
            w[2 + (row + j / 2) * HX_COLS + col + j % 2] += strength - 50 * j;
    };
    if (x >= 0) spot(x, 14, 1800);
    if (peer) spot(48, 30, peerStrength);
    w[fw + 9] = ++serial;
    w[fw + 54] = w[fw + 55] = x >= 0 || peer || hint ? 0 : 0xffff;
    for (int i = 2; i < fw + 128; ++i) w[1] -= w[i];
}
static int readScan(uint64_t dt = tick) {
    now = start += dt;
    edge();
    int rc = sampleSpi(contacts, true);
    if (!ioError) assert(gTouch.scanStart == start);
    assert(geniPending() == midEdge);
    return rc;
}
static void begin(bool peer = false) {
    bus = Bus{};
    gTouch = {};
    gTouchIrq.armed = 1;
    gk_hx_begin(&solver);
    duration = 3000000;
    frame(-1);
    assert(readScan() == 0);
    frame(10, peer);
    assert(readScan() == 0 && !bus.lastContact);
    frame(11, peer);
    assert(readScan() == (peer ? 2 : 1) && !solver.filter_rate_hz);
    frame(12, peer);
    assert(readScan() == (peer ? 2 : 1) && solver.filter_rate_hz == 120);
}
static void controls() {
    begin();
    auto last = bus.lastContact;
    auto seq = solver.frame_seq;
    midEdge = true;
    bus.wire[2565] ^= 1; // Unchecked scratch bytes cannot turn a repeat into a new sample.
    assert(readScan() == kSpiDuplicate && bus.lastContact == last);
    midEdge = false;
    assert(readScan() == kSpiDuplicate && solver.frame_seq == seq);
    duration = 5000000;
    frame(13);
    assert(readScan() == 1 && solver.filter_rate_hz == 40 && gTouch.dupes == 2);
    assert(readScan() == kSpiDuplicate && readScan() == kSpiDuplicate);
    assert(readScan() == 1 && solver.filter_rate_hz == 40); // bounded dedupe
    last = bus.lastContact;
    ioError = true;
    assert(readScan() == -10);
    ioError = false;
    memset(bus.wire, 0, sizeof(bus.wire));
    assert(readScan() == -1 && bus.lastContact == last);
    frame(14);
    ++bus.wire[1];
    assert(readScan() == -2 && bus.lastContact == last);
    frame(14);
    assert(readScan() == 1 && solver.filter_rate_hz == 30);
    last = bus.lastContact;
    frame(15);
    ++bus.wire[2 + HX_PIXELS + 6]; // Valid checksum, firmware reset marker.
    --bus.wire[1];
    assert(readScan() == -3 && bus.lastContact == last);
    frame(15);
    assert(readScan() == 1 && solver.filter_rate_hz == 60);
    frame(16);
    assert(readScan(5 * tick) == 1 && solver.filter_rate_hz == 24);
    frame(-1);
    assert(readScan() == 1);
    frame(-1);
    assert(readScan() == 0 && !bus.lastContact);
    frame(10);
    assert(readScan(100 * tick) == 0);
    frame(11);
    assert(readScan() == 1 && !solver.filter_rate_hz);
    clearSpiContacts();
    assert(!bus.lastContact && !bus.hasLastHash);
    begin(true);
    frame(-1, true);
    assert(readScan() == 2 && bus.lastContact == start);
    frame(13, true);
    assert(readScan() == 2 && solver.filter_rate_hz == 120);
    clearSpiContacts();
    gk_hx_begin(&solver);
    bus.timedFilter = false;
    frame(-1); // Establish the untouched raw baseline before a new DOWN.
    assert(readScan() == 0);
    auto timed = gTouch.timedScans;
    for (int i = 0; i < 4; ++i) {
        frame(10 + i);
        assert(readScan() == (i != 0));
    }
    assert(!solver.filter_rate_hz && !bus.lastContact && timed == gTouch.timedScans);
    puts("PASS IRQ, duplicates, rejected reads, reset, burst, UP, clear, live peer, untimed");
}
static bool held(unsigned misses, uint64_t dt) {
    begin();
    auto last = bus.lastContact;
    auto timed = gTouch.timedScans;
    auto &track = solver.tracks[contacts[0].id - 1];
    auto fx = track.fx;
    for (unsigned i = 1; i <= misses; ++i) {
        frame(-1, false, misses > 1);
        assert(readScan(dt) == 1 && track.missed == i && track.fx == fx);
    }
    bool preserved = bus.lastContact == last && gTouch.timedScans == timed;
    frame(13);
    assert(readScan(dt) == 1 && !track.missed);
    unsigned expected = unsigned((1000000000ULL + (start - last) / 2) / (start - last));
    printf("held=%u dt=%llu ns preserved=%d rate=%d expected=%u\n", misses,
           (unsigned long long)dt, preserved, solver.filter_rate_hz, expected);
    return preserved && solver.filter_rate_hz == int(expected) &&
           gTouch.filterHz == expected && gTouch.timedScans == timed + 1;
}

// A weak, unconfirmed neighbour must not advance the held finger's clock.
// Compare the actual filter state to HX run with the known scan-start span.
static bool mixedGap() {
    begin();
    const int id = contacts[0].id;
    const auto timed = gTouch.timedScans;
    const auto last = start;
    frame(-1, true, false, 750);
    assert(readScan(9000000) == 1 && contacts[0].id == id);
    const auto &t = solver.tracks[id - 1];
    assert(t.missed == 1);
    unsigned pending = 0;
    for (const auto &other : solver.tracks)
        if (other.active && other.debounce && !other.missed) ++pending;
    assert(pending == 1);
    auto seq = solver.frame_seq;
    midEdge = true;
    assert(readScan(7000000) == kSpiDuplicate);
    midEdge = false;
    frame(13);
    ++bus.wire[1];
    assert(readScan(10000000) == -2 && solver.frame_seq == seq && t.missed == 1);
    frame(13);
    static hx_algo reference;
    reference = solver;
    GkContact out[10]{};
    assert(gk_hx_set_interval(&reference, 40000000) == 25);
    assert(gk_hx_decode(&reference, bus.wire, sizeof(bus.wire), out) == 1);
    const auto &ref = reference.tracks[id - 1];
    assert(readScan(14000000) == 1 && start - last == 40000000);
    assert(out[0].id == id && contacts[0].id == id && !t.missed && !ref.missed);
    bool same = t.fx == ref.fx && t.fy == ref.fy && t.fvx == ref.fvx && t.fvy == ref.fvy &&
                contacts[0].x == out[0].x && contacts[0].y == out[0].y;
    printf("mixed rate=%d expected=25 fx=%d/%d fvx=%d/%d match=%d\n",
           solver.filter_rate_hz, t.fx, ref.fx, t.fvx, ref.fvx, same);
    bool ok = same && solver.filter_rate_hz == 25 && bus.lastContact == start &&
              gTouch.timedScans == timed + 1 && gTouch.filterHz == 25;
    frame(14);
    assert(readScan() == 1 && solver.filter_rate_hz == 120 && bus.lastContact == start);
    return ok;
}

// Keep both tracks to the firmware-hint limit, then require a real UP.
// A delayed new DOWN must start on the nominal rate, even after ID reuse.
static bool expiry() {
    begin(true);
    const int oldId = contacts[0].id;
    auto last = start;
    auto timed = gTouch.timedScans;
    unsigned limit = solver.track_lost_frames;
    assert(limit > 1 && limit < 255);
    for (unsigned i = 1; i <= limit; ++i) {
        frame(-1, false, true);
        assert(readScan() == 2);
        for (int j = 0; j < 2; ++j)
            assert(solver.tracks[contacts[j].id - 1].missed == i);
    }
    bool preserved = bus.lastContact == last && timed == gTouch.timedScans;
    frame(-1, false, true);
    assert(readScan() == 0 && !bus.lastContact && !solver.touch_active);
    frame(35);
    assert(readScan(1000000000) == 0 && gk_hx_starting(&solver));
    frame(35);
    assert(readScan() == 1 && !solver.filter_rate_hz && bus.lastContact == start);
    assert(contacts[0].id == oldId);
    printf("two held limit=%u preserved=%d UP and new DOWN passed\n", limit, preserved);
    return preserved && gTouch.timedScans == timed;
}
// Exercise the real per-bus desktop route. A firmware hint whose centroid
// vanished, then one blank scan, must not split a moving desktop drag.
// Native touch retains its shorter expiry. Held samples cannot advance
// the SPI timestamp used for the next filter update.
static void desktopGap(bool desktop) {
    begin();
    bus.desktopDrag = desktop;
    const int id = contacts[0].id;
    const uint64_t last = bus.lastContact;
    const auto timed = gTouch.timedScans;
    frame(-1, false, true);
    assert(readScan() == 1 && contacts[0].held && contacts[0].id == id);
    assert(bus.lastContact == last && gTouch.timedScans == timed);
    frame(-1);
    if (!desktop) {
        assert(readScan() == 0 && !bus.lastContact);
        return;
    }
    assert(readScan() == 1 && contacts[0].held && contacts[0].id == id);
    assert(bus.lastContact == last && gTouch.timedScans == timed);
    frame(13);
    assert(readScan() == 1 && !contacts[0].held && contacts[0].id == id);
    assert(bus.lastContact == start && gTouch.timedScans == timed + 1);
    assert(solver.filter_rate_hz == 40);
    frame(-1);
    assert(readScan() == 1 && contacts[0].held);
    frame(-1);
    assert(readScan() == 0 && !bus.lastContact);
}
} // namespace gaokun
int main() {
    using namespace gaokun;
    setbuf(stdout, nullptr);
    controls();
    bool ok = held(1, tick);
    ok &= held(1, 2 * tick);
    ok &= held(2, tick);
    ok &= mixedGap();
    ok &= expiry();
    desktopGap(false);
    desktopGap(true);
    puts("PASS native and desktop SPI gap routing, resume interval and lift");
    return ok ? 0 : 1;
}
