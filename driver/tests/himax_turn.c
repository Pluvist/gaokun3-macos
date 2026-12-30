// SPDX-License-Identifier: GPL-2.0-only
// Link with the generated hx-algo.c and the board's HimaxFrame.c.
#include <assert.h>
#include <stdio.h>
#include "HimaxFrame.h"
#include "hx-algo.h"

#ifndef PATCHED
#define PATCHED 1
#endif
enum { status = 2 + HX_PIXELS };
static struct hx_algo a;
static uint16_t w[5132/2];
static unsigned seed, live, downs, seq;

static int jitter(void)
{
    seed = seed * 1664525u + 1013904223u;
    return (int)((seed >> 16) % 41) - 20;
}

static int scan_frame(int col, int strength, int spread)
{
    w[0] = 0xa55a;
    for (int i = 2; i < status; ++i) w[i] = 0x7ffe + jitter();
    w[status+9] = ++seq;
    w[status+54] = w[status+55] = strength ? 0 : 0xffff;
    if (strength)
        for (int i = 0; i < 4; ++i) {
            int cell = 2 + (15+i/2)*60 + col + i%2;
            int rows = spread < 0 ? -spread : spread;
            w[cell + 60*rows] += strength - 50*i;
            if (spread > 0) w[cell - 60*rows] += strength - 50*i;
        }
    unsigned sum = 0;
    for (int i = 2; i < status+128; ++i) sum += w[i];
    w[1] = (uint16_t)(0u - sum);
    gk_hx_set_interval(&a, !live ? 0 : seq & 1 ? 8333333 : 16666667);
    struct GkContact out[10];
    int n = gk_hx_decode(&a, w, sizeof(w), out);
    assert(n >= 0 && n <= 10);
    unsigned mask = 0;
    for (int i = 0; i < n; ++i) {
        assert(!out[i].palm && out[i].id >= 1 && out[i].id <= 10);
        mask |= 1u << (out[i].id - 1);
    }
    downs += __builtin_popcount(mask & ~live);
    live = mask;
    return n;
}

static int scan(int col, int strength)
{
    return scan_frame(col, strength, 0);
}

/*
 * A moving contact leaves the old slot, then a second contact lands laterally
 * and continues away from that trajectory.  The stationary contact is a
 * bystander and must keep its slot.  Feed the tracker directly so this case
 * stays deterministic and does not depend on sensor-frame shaping.
 */
static void lateral_replacement(void)
{
    struct hx_algo state;
    const struct input_mt_pos bystander = { 2200, 1200 };
    const int old_origin = 1000;
    const int old_y = 400;

    memset(&state, 0, sizeof(state));
    hx_algo_init_defaults(&state);
    state.touch_active = true;
    for (int t = -6; t <= 0; ++t) {
        struct input_mt_pos p[2] = {
            bystander, { (s16)(old_origin + 103 * t), old_y }
        };
        state.contact_count = 2;
        for (int i = 0; i < 2; ++i) {
            state.contacts[i].x = p[i].x;
            state.contacts[i].y = p[i].y;
            state.contacts[i].area = 8;
            state.contacts[i].signal_sum = 4000;
        }
        hx_track_contacts(&state, p, 2);
    }
    assert(state.tracks[0].active && state.tracks[1].active);
    assert(state.tracks[0].x == bystander.x && state.tracks[0].y == bystander.y);
    for (int t = 1; t <= 5; ++t) {
        int u = t;
        struct input_mt_pos p[2] = {
            bystander,
            { (s16)(old_origin - 38 + (u >= 2 ? 46 : 0) +
                    (u >= 3 ? (u - 2) * 46 : 0)),
              (s16)(old_y + 76 + (u >= 2 ? 76 : 0) +
                    (u >= 3 ? (u - 2) * 76 : 0)) }
        };
        state.contact_count = 2;
        for (int i = 0; i < 2; ++i) {
            state.contacts[i].x = p[i].x;
            state.contacts[i].y = p[i].y;
            state.contacts[i].area = 8;
            state.contacts[i].signal_sum = 4000;
        }
        hx_track_contacts(&state, p, 2);
        assert(state.tracks[0].active && state.tracks[0].x == bystander.x &&
               state.tracks[0].y == bystander.y);
        if (t == 3) {
            /* Baseline fails here by reusing old slot 2 for the new finger. */
            assert(state.tracks[1].missed != 0);
            assert(state.tracks[2].active && state.tracks[2].x == p[1].x &&
                   state.tracks[2].y == p[1].y);
        }
    }
}

int main(void)
{
    lateral_replacement();
#if PATCHED
    // A drag leaves at the edge. Two independent starts move apart.
    // A negative spread omits one of them for the confirmation scan.
    for (int lost = 0; lost < 2; ++lost) {
        seed = seq = live = downs = 0;
        gk_hx_begin(&a);
        assert(!scan(0, 0));
        for (int i = 0; i <= 6; ++i)
            assert(scan(46 + 2*i, 1600) == !!i);
        unsigned ending = live;
        assert(scan_frame(57, 1600, 2) == 1);
        assert(scan_frame(56, 1600, 3) == 1);
        assert(scan_frame(55, 1600, lost ? -4 : 4) == 3-lost);
        assert(scan_frame(54, 1600, 5) == 2);
        assert(downs == 3 && !(live & ending));
        assert(scan(0, 0) == 2 && scan(0, 0) == 0);
    }
#endif
    int split = 0, merged = 0, false_downs = 0, up = 0;
    for (int mode = 0; mode < 3; ++mode) {
        for (unsigned k = 0; k < 64; ++k) {
            seed = k;
            seq = live = downs = 0;
            gk_hx_begin(&a);
            assert(!scan(0, 0));
            int dir = (k & 1) ? -1 : 1;
            int x = 12 + k%33;
            // Hold, bridge a missed sample, then drag or lift.
            for (int i = 0; i < 32; ++i)
                assert(scan(x, i == 17 ? 0 : 3700 + jitter()) == !!i);
            unsigned original = live;
            if (mode) {
                assert(scan(x+2*dir, 3700) == 1);
                assert(scan(x+4*dir, mode == 1 ? 3700 : 1100) == 1);
                const struct hx_track *t = &a.tracks[__builtin_ctz(original)];
                assert(t->signal_sum >= a.debounce_strong);
                assert((t->signal_sum*100 < a.track_tap_fall*t->sig_peak) == (mode == 2));
                for (int i = 1; i <= 5; ++i) scan(x+(4-2*i)*dir, 1600);
                if (mode == 1) split += downs != 1 || live != original;
                else merged += downs != 2 || live == original;
            } else {
                false_downs += downs - 1;
            }
            int scans = 0;
            do {
                ++scans;
                assert(scans <= 4);
            } while (scan(0, 0));
            up += scans;
            assert(scans == 2);
        }
    }
    printf("hold false_downs=%d, UP scans=%d/192, split reversals=%d/64, lost retaps=%d/64\n",
           false_downs, up, split, merged);
    fflush(stdout);
    assert(!false_downs && !merged && split == (PATCHED ? 0 : 64));
}
