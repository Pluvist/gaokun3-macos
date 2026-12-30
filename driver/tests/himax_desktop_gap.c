// SPDX-License-Identifier: GPL-2.0-only
// HX83121A regression: a weak centroid with a firmware tip, then one empty scan.
// The desktop pointer must keep the button held until the next real sample.
#include <assert.h>
#include <stdio.h>
#include "HimaxFrame.h"
#include "hx-algo.h"

static struct hx_algo solver;
static struct GkContact points[10];
static unsigned serial;

static int sample(bool desktop, bool hint, bool live, int dx)
{
    enum { FW = 2 + HX_PIXELS };
    uint16_t f[5132/2] = {0xa55a};
    for (int i = 2; i < FW; ++i) f[i] = 0x7ffe;
    if (live) {
        for (int i = 0; i < 4; ++i)
            f[2 + (19+i/2)*HX_COLS + 29+i%2] += 2048 + (i%2 ? 96 : -96)*dx;
    }
    f[FW+9] = ++serial;
    f[FW+54] = f[FW+55] = hint ? 0 : 0xffff;
    for (int i = 2; i < FW+128; ++i) f[1] -= f[i];
    const unsigned limit = solver.track_fw_lost_frames;
    int n = desktop ? gk_hx_decode_desktop(&solver, f, sizeof(f), points)
                    : gk_hx_decode(&solver, f, sizeof(f), points);
    assert(solver.track_fw_lost_frames == limit);
    assert(n >= 0 && n <= 10);
    return n;
}

static void start(bool desktop, int sign)
{
    gk_hx_begin(&solver);
    assert(solver.track_fw_lost_frames == 1 && !sample(desktop,false,false,0));
    for (int i = 0; i < 3; ++i)
        assert(sample(desktop,true,true,sign*16) == !!i);
    for (int i = 0; i < 13; ++i)
        assert(sample(desktop,true,true,-sign*8) == 1);
    assert(solver.touch_active && !solver.tracks[0].anchored && !points[0].held);
}

static void missing(void)
{
    assert(sample(true,true,false,0) == 1 && points[0].held);
    assert(solver.fw_finger && solver.tracks[0].missed == 1);
}

int main(void)
{
    assert(sizeof(solver) == gk_hx_state_size());
    for (int sign = -1; sign <= 1; sign += 2) {
        start(false,sign);
        assert(sample(false,true,false,0) == 1 && points[0].held);
        assert(!sample(false,false,false,0)); // native path unchanged

        start(true,sign);
        assert(sample(true,false,false,0) == 1 && points[0].held);
        assert(!sample(true,false,false,0));  // ordinary lift

        start(true,sign);
        missing();
        const int x = points[0].x;
        assert(sample(true,false,false,0) == 1 && points[0].held);
        assert(points[0].id == 1 && points[0].x == x);
        assert(sample(true,true,true,-sign*10) == 1 && !points[0].held);
        assert(points[0].id == 1 && !solver.stats.tracks_lost);

        start(true,sign);
        missing();
        assert(sample(true,false,false,0) == 1 && points[0].held);
        assert(!sample(true,false,false,0));  // cannot extend indefinitely

        for (int kind = 0; kind < 6; ++kind) {
            start(true,sign);
            missing();
            switch (kind) {
            case 0: solver.tracks[0].anchored = true; break;
            case 1: solver.tracks[0].palm = true; break;
            case 2: solver.tracks[0].debounce = 1; break;
            case 3: solver.tracks[1] = solver.tracks[0]; break;
            case 4: solver.gk_cancel.id = 1; break;
            case 5: solver.track_fw_lost_frames = 0; break;
            }
            // A withdrawn palm can stay active as a cancellation marker.
            // Match the native decision and never deliver a live finger.
            static struct hx_algo saved;
            saved = solver;
            const int normal = sample(false,false,false,0);
            const bool active = solver.tracks[0].active;
            solver = saved;
            --serial;
            const int drag = sample(true,false,false,0);
            assert(drag == normal && solver.tracks[0].active == active);
            for (int i = 0; i < drag; ++i) assert(points[i].palm);
        }
    }
    puts("PASS desktop weak-frame gap, stable ID, ordinary lift, native and withdrawal controls");
}
