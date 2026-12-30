// SPDX-License-Identifier: GPL-2.0-only
// Synthetic full-size sensor frames through the board decoder, including UP.
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "HimaxFrame.h"
#include "hx-algo.h"

static struct hx_algo state;
static struct GkContact out[10];
static unsigned seed = 0x83b240a5u;

static int jitter(int n)
{
    seed = 1664525u * seed + 1013904223u;
    return (int)((seed >> 8) % (2*n+1)) - n;
}

static int scan(int col, int row, int signal, int skew, int period)
{
    enum { status = 2 + HX_PIXELS };
    uint16_t w[5132/2] = { 0xa55a };
    for (int i = 0; i < HX_PIXELS; i++) w[i+2] = 0x7ffe + jitter(8);
    w[status+54] = w[status+55] = signal ? 0 : 0xffff;
    if (signal) {
        for (int y = row; y < row+2; y++)
            for (int x = col; x < col+2; x++)
                w[2 + y*HX_COLS + x] += signal + (x == col ? skew : -skew) + jitter(48);
    }
    for (int i = 2; i < status+128; i++) w[1] -= w[i];
    gk_hx_set_interval(&state, period);
    return gk_hx_decode(&state, w, sizeof(w), out);
}

// The first reverse sample can be either a real turn or one bad scan.
// Replay identical prefixes, then continue the turn or return to the apex.
static void turn_or_spike(void)
{
    for (int k = 0; k < 64; k++) {
        const int dir = k & 1 ? -1 : 1;
        const int period = k & 2 ? 16666667 : 8333333;
        const int row = k & 4 ? 0 : 18;
        const int apex = 28 + 6 * dir;
        for (int spike = 0; spike <= 1; spike++) {
            seed = 0x4502ab20u + 3 * k;
            gk_hx_begin(&state);
            assert(scan(0, 0, 0, 0, 0) == 0);
            assert(scan(28, row, 1250, 0, period) == 0);
            assert(scan(28, row, 1250, 0, period) == 1);
            const int id = out[0].id;
            assert(id >= 1 && id <= HIMAX_MAX_TOUCH);
            const struct hx_track *t = &state.tracks[id - 1];
            for (int i = 1; i <= 6; i++) {
                assert(scan(28 + i * dir, row, 1250, 0, period) == 1);
                assert(out[0].id == id && !out[0].palm && !t->missed);
            }
            const int top = out[0].x, raw = t->x;
            // A skewed footprint puts the centroid over one pitch back.
            // Limit the unconfirmed excursion to one pitch in the report.
            assert(scan(apex - dir, row, 1250, 500 * dir, period) == 1);
            assert(out[0].id == id && !out[0].palm && !t->missed);
            assert((raw - t->x) * dir > 2560 / HX_COLS);
            int back = (out[0].x - top) * dir;
            assert(back > 0 && back <= 2560 / HX_COLS);

            const int next = spike ? apex : apex - 2 * dir;
            assert(scan(next, row, 1250, 0, period) == 1);
            assert(out[0].id == id && !out[0].palm && !t->missed);
            if (spike) {
                assert(abs(out[0].x - top) <= 1);
            } else {
                // A sustained turn must catch up to within 1/5 pitch.
                assert(abs(2559 - out[0].x - t->x) <= 2560 / HX_COLS / 5);
            }
            assert(scan(next, row, 480, 105 * dir, period) == 1);
            assert(out[0].id == id && !t->missed && 2 * t->signal_sum < t->sig_peak);
            const struct GkContact last = out[0];
            assert(scan(0, 0, 0, 0, period) == 1 && t->missed == 1);
            assert(out[0].id == id && out[0].x == last.x && out[0].y == last.y);
            assert(scan(0, 0, 0, 0, period) == 0);
            assert(!t->active && !gk_hx_starting(&state));
        }
    }
}

int main(void)
{
    unsigned samples = 0;
    double steps = 0;
    for (int k = 0; k < 128; k++) {
        const int dir = k & 1 ? -1 : 1;
        const int row = k & 2 ? 38 : 0;
        int col = k & 1 ? 58 : 0;
        const int p = k & 4 ? 16666667 : 8333333;
        const int move = k & 8;
        gk_hx_begin(&state);
        assert(scan(col, row, 0, 0, 0) == 0);
        assert(scan(col, row, 1250, 0, 0) == 0);
        assert(scan(col, row, 1250, 0, 0) == 1 && !out[0].palm);
        const struct GkContact down = out[0];
        if (move) {
            col += dir;
            assert(scan(col, row, 1250, 0, p) == 1);
            assert((down.x-out[0].x)*dir > state.track_tap_radius);
        }
        for (int i = 0; i < 80; i++) {
            struct GkContact prev = out[0];
            // First empty scan is a dropout. Later scans weaken asymmetrically.
            int signal = i == 32 ? 0 : i >= 78 ? 480 : 1250;
            assert(scan(col, row, signal, i >= 78 ? 105*dir : jitter(90),
                        i % 9 ? p : 25000000) == 1);
            assert(out[0].id == down.id && !out[0].palm);
            int dx = out[0].x-prev.x, dy = out[0].y-prev.y;
            if (!move || !signal) assert(!dx && !dy);
            if (move && i >= 8 && i < 78) {
                steps += dx*dx + dy*dy;
                samples++;
            }
        }
        assert(scan(col, row, 0, 0, p) == 1 && out[0].id == down.id);
        assert(scan(col, row, 0, 0, p) == 0);
        assert(scan(col, row, 0, 0, 0) == 0);
        // Reject an isolated spike at the opposite corner after UP.
        assert(scan(58-col, 38-row, 1250, 0, 0) == 0);
        assert(scan(col, row, 0, 0, 0) == 0 && !gk_hx_starting(&state));
    }
    turn_or_spike();
    assert(samples == 4480 && steps / samples < 0.52 * 0.52);
    printf("PASS 128 corner sequences, DOWN=2 UP=2 false_events=0 "
           "post-slide hold step RMS=%.6f n=%u\n", sqrt(steps/samples), samples);
    return 0;
}
