// SPDX-License-Identifier: BSD-2-Clause-Patent
// clang++ -std=c++17 -O2 -Iboard/gaokun3/native tests/tprec_filter_host.cpp
// Point -I at the baseline tree to measure the same paths before the fix.
#include "Himax/GaokunHimaxFilter.h"
#include <assert.h>
#include <stdio.h>

using namespace gaokun::himax;

namespace {

constexpr auto cfg = kGaokun3Defaults;

bool at(Point p, int x, int y) { return p.x == x && p.y == y; }
int magnitude(int x) { return x < 0 ? -x : x; }
int pixel(int q8) { return (q8 + 128) / 256; }

// Synthetic continuous position and noise in Q8. As in HimaxFrame.c, the
// contact passed to TrackFilter has already been quantized to whole pixels.
struct Replay {
    TrackFilter filter{};
    uint32_t seed = 0x83121a;
    int64_t error = 0;
    int peak = 0, changes = 0, samples = 0;
    Point previous{};

    int noise(int radius) {
        seed = seed * 1664525U + 1013904223U;
        return static_cast<int>(seed >> 16) * (2 * radius + 1) / 65536 - radius;
    }

    Replay(int x, int y) {
        // The production caller passes zero signal. Start a drag outside
        // the tap radius, then settle before scoring the unlocked track.
        filter.update(x - 24, y, 0, cfg);
        previous = filter.update(x, y, 0, cfg);
        assert(!filter.tapLocked && at(previous, x, y));
        for (int i = 0; i < 32; ++i) filter.update(x, y, 0, cfg);
    }

    Point sample(int xQ8, int yQ8, int radius = 0) {
        const int x = pixel(xQ8 + noise(radius));
        const int y = pixel(yQ8 + noise(radius));
        const Point p = filter.update(x, y, 0, cfg);
        assert(p.x >= 0 && p.x < kPanelSizeX && p.y >= 0 && p.y < kPanelSizeY);
        const int dx = magnitude(256 * p.x - xQ8), dy = magnitude(256 * p.y - yQ8);
        error += dx + dy;
        if (dx > peak) peak = dx;
        if (dy > peak) peak = dy;
        changes += !at(previous, p.x, p.y);
        previous = p;
        ++samples;
        return p;
    }

    int report(const char *name) const {
        const int mae = static_cast<int>(1000 * error / (256 * samples));
        printf("%-12s frames=%4d  mean_L1_mpx=%4d  max_axis_mpx=%5d  changes=%d\n",
               name, samples, mae, peak * 1000 / 256, changes);
        return mae;
    }
};

void contactLifecycle() {
    TrackFilter f{};
    assert(at(f.update(0, 0, 100, cfg), 0, 0));
    assert(at(f.update(12, 16, 100, cfg), 0, 0)); // radius inclusive
    assert(at(f.update(60, 0, 59, cfg), 0, 0));   // collapsing signal
    assert(at(f.update(61, 0, 59, cfg), 61, 0));
    assert(!f.tapLocked);
    f.reset(); // slot released, then reused on the opposite edge
    assert(!f.active && at(f.update(2559, 1599, 0, cfg), 2559, 1599));
    assert(at(f.update(2538, 1599, 0, cfg), 2538, 1599));
    FilterConfig off = cfg;
    off.minCutoffMHz = 0;
    assert(at(f.update(300, 500, 0, off), 300, 500));
    off = cfg;
    off.rateHz = 0;
    assert(at(f.update(301, 499, 0, off), 301, 499));

    // An arrival on just one edge must leave fractional motion on the
    // perpendicular axis. Tiny edge noise should not bypass the filter.
    f.reset();
    f.update(40, 1540, 0, cfg);
    f.update(16, 1570, 0, cfg);
    f.update(0, 1571, 0, cfg);
    assert(f.fyQ8 > 1570 * 256 && f.fyQ8 < 1571 * 256);
}

bool mixedCadence(bool varyRate) {
    // Follow a panel edge at 1920 px/s. The caller currently always supplies
    // 120 Hz. Also exercise a changing nominal rate on the same timed path.
    TrackFilter slots[10]{};
    auto &drag = slots[9];
    auto &tap = slots[0];
    FilterConfig c = cfg;
    assert(at(drag.update(24, 1599, 0, c), 24, 1599));
    assert(at(drag.update(0, 1599, 0, c), 0, 1599));
    assert(at(tap.update(2559, 0, 0, c), 2559, 0));
    int total = 0, peak = 0, reports = 0, reversal = 0;
    bool landed = false;
    for (int tick = 1; tick <= 240; ++tick) {
        const bool halfRate = ((tick - 1) / 60) % 2 != 0;
        if (halfRate && tick % 2) continue;
        if (tick == 38 || tick == 39 || tick == 116 || tick == 182) continue;
        c.rateHz = varyRate && halfRate ? 60 : 120;
        const int x = (tick <= 120 ? tick : 240 - tick) * 16;
        const Point p = drag.update(x, 1599, 0, c);
        assert(p.y == 1599 && p.x >= 0 && p.x <= 1920);
        if (tick == 121) reversal = magnitude(p.x - x);
        if (tick == 240) landed = p.x == 0 && drag.fxQ8 == 0;
        const int error = magnitude(p.x - x);
        if (error > peak) peak = error;
        total += error;
        ++reports;
        // A valid report omitting one ID frees only that slot.
        if (tick == 120) tap.reset();
        else if (tick < 120) assert(at(tap.update(2558, 1, 0, c), 2559, 0));
        else assert(at(tap.update(0, 0, 0, c), 0, 0));
    }
    int settled = 0;
    for (int i = 1; i <= 256; ++i) {
        const Point p = drag.update(0, 1599, i, c);
        if (!settled && at(p, 0, 1599) && !drag.fxQ8 && !drag.fvx) settled = i;
    }
    assert(drag.peakSignal == 256);
    const bool edgeStable = at(drag.update(1, 1598, 0, c), 0, 1599);
    // Same explicit cancellation as lid close or SPI restart with no UP.
    for (auto &slot : slots) slot.reset();
    for (const auto &slot : slots) assert(!slot.active && !slot.tapLocked);
    assert(at(drag.update(2559, 0, 0, cfg), 2559, 0));
    assert(at(tap.update(0, 1599, 0, cfg), 0, 1599));
    printf("60/120 Hz (%s config) reports=%d mean_mpx=%d peak_px=%d reversal_px=%d "
           "settled_frame=%d (0 if >256)\n", varyRate ? "varying" : "fixed",
           reports, 1000 * total / reports, peak, reversal, settled);
    return reports == 176 && peak <= 1 && reversal <= 1 && landed && edgeStable &&
           settled > 0 && settled <= 16;
}

} // namespace

int main() {
    contactLifecycle();
    const bool fixed = mixedCadence(false);
    const bool varying = mixedCadence(true);
    Replay line(400, 800), steep(800, 800), parked(900, 600), centered(900, 600);
    for (int i = 1; i <= 512; ++i) {
        line.sample(400 * 256 + i * 96, 800 * 256 - i * 64, 96);
        steep.sample(800 * 256 - i * 64, 800 * 256 + i * 256, 96);
    }
    for (int i = 0; i < 2048; ++i) {
        // Half-pixel centroid with +/-0.375 px noise crosses the rounding
        // boundary. Also exercise an integer centroid with +/-0.75 px noise.
        parked.sample(900 * 256 + 128, 600 * 256 - 128, 96);
        centered.sample(900 * 256, 600 * 256, 192);
    }
    Replay corner(400, 700);
    for (int i = 1; i <= 96; ++i) corner.sample((400 + i) * 256, 700 * 256);
    for (int i = 1; i <= 96; ++i) corner.sample(496 * 256, (700 + i) * 256);
    for (int i = 1; i <= 96; ++i) corner.sample((496 - i) * 256, 796 * 256);
    Replay fast(100, 200);
    for (int i = 1; i <= 30; ++i) fast.sample((100 + i * 50) * 256, 200 * 256);
    const Point reversed = fast.sample(1570 * 256, 200 * 256);
    for (int i = 2; i <= 40; ++i) fast.sample((1600 - i * 30) * 256, 200 * 256);
    Replay jump(100, 100);
    for (int i = 0; i < 8; ++i) {
        jump.sample(2559 * 256, 1599 * 256);
        jump.sample(0, 0);
        jump.sample(0, 0);
    }
    Replay stop(800, 500);
    int first = 0;
    for (int i = 1; i <= 128; ++i) {
        const Point p = stop.sample(801 * 256, 499 * 256);
        if (!first && at(p, 801, 499)) first = i;
    }
    const int lineError = line.report("slow");
    const int steepError = steep.report("steep");
    parked.report("half pixel");
    centered.report("centered");
    const int cornerError = corner.report("corner");
    fast.report("reversal");
    jump.report("jump");
    printf("reversal error=%d px  1px step=%d frames  rest Q8 error=(%d,%d)\n",
           reversed.x - 1570, first, stop.filter.fxQ8 - 801 * 256, stop.filter.fyQ8 - 499 * 256);
    fflush(stdout);
    // Keep both lines below two pixels of combined error. A stronger gain
    // can improve the lines but destabilize the integer-centered trace.
    const bool lines = lineError < 2000 && steepError < 2000;
    const bool turns = cornerError < 1500 && corner.peak <= 2 * 256;
    const bool stable = parked.changes < 128 && parked.peak == 128 && centered.changes == 0;
    const bool motion = at(reversed, 1570, 200) && fast.peak <= 256 && jump.peak == 0;
    const bool settled = first > 0 && first <= 6 && stop.changes == 1 &&
        stop.filter.fxQ8 == 801 * 256 && stop.filter.fyQ8 == 499 * 256 &&
        stop.filter.fvx == 0 && stop.filter.fvy == 0;
    return fixed && varying && lines && turns && stable && motion && settled ? 0 : 1;
}
