// SPDX-License-Identifier: GPL-2.0-only
// Replay measured centroids through the generated HX83121A tracker. The
// simulated clock is the time between accepted scans, never a target FPS.
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "HimaxFrame.h"
#include "hx-algo.h"

static struct hx_algo a;
static unsigned seed = 0x24b6a55a;

static int noise(int bound)
{
    seed = seed * 1664525u + 1013904223u;
    return (int)((seed >> 8) % (2 * bound + 1)) - bound;
}

struct point { int x, y; };

static struct point sample(int x, int y, unsigned hz, int signal, bool finger)
{
    struct input_mt_pos pos = {x, y};
    struct hx_track prior = a.tracks[0];
    a.fw_finger = finger;
    a.contact_count = 1;
    a.contacts[0].signal_sum = signal;
    gk_hx_set_interval(&a, (1000000000ULL + hz / 2) / hz);
    hx_track_contacts(&a, &pos, 1);
    struct hx_track *t = &a.tracks[0];
    assert(t->active && !t->palm && !t->missed && !t->debounce);
    assert(t->x == x && t->y == y && a.stats.tracks_new == 1);
    if (t->age >= a.track_start_debounce)
        a.touch_active = true;
    if (prior.active && !prior.anchored) {
        assert(t->fx >= min(prior.fx, x * 256) && t->fx <= max(prior.fx, x * 256));
        assert(t->fy >= min(prior.fy, y * 256) && t->fy <= max(prior.fy, y * 256));
    }
    struct point out;
    hx_track_report_pos(&a, t, &out.x, &out.y);
    assert(out.x >= 0 && out.x < 2560 && out.y >= 0 && out.y < 1600);
    return out;
}

static void begin(void)
{
    gk_hx_begin(&a);
    for (int i = 0; i < 3; ++i) {
        struct point p = sample(1280, 800, 120, 5400, true);
        assert(p.x == 1280 && p.y == 800 && a.tracks[0].anchored);
    }
}

static void guards(void)
{
    for (int dir = -1; dir <= 1; dir += 2) {
        for (int mode = 0; mode < 7; ++mode) {
            begin();
            for (int i = 1; i <= 16; ++i) {
                int x = mode == 0 ? (i >= 6 ? 12 : 0) : i;
                if (mode == 1) x = noise(4);
                if (mode == 2) x = (i % 2) ? i : i - 2;
                int signal = mode == 3 ? 1100 : mode == 4 ? 3600 : 5400;
                struct point out = sample(1280 + dir * x, 800, mode == 5 ? 30 : 120,
                                          signal, mode != 6);
                assert(a.tracks[0].anchored && out.x == 1280 && out.y == 800);
            }
        }
        begin();
        for (int i = 1; i <= 9; ++i)
            sample(1280 + dir * i, 800, 120, 5400, true);
        a.contact_count = 0;
        hx_track_contacts(&a, NULL, 0);
        assert(a.tracks[0].missed == 1);
        assert(sample(1280 + dir * 11, 800, 120, 5400, true).x == 1280);
        gk_hx_clear_contacts(&a);
        assert(!a.tracks[0].active && !a.touch_active);
        begin();
        for (int i = 1; i <= 16; ++i) {
            struct input_mt_pos pair[2] = {{1280 + dir * i, 800}, {2000, 1300}};
            a.contact_count = 2;
            a.contacts[0].signal_sum = a.contacts[1].signal_sum = 5400;
            hx_track_contacts(&a, pair, 2);
            assert(a.tracks[0].anchored && a.tracks[1].active);
        }
    }
}

static int onset(void)
{
    int first = 0;
    for (int k = 0; k < 8; ++k) {
        begin();
        int dir = (k & 1) ? -1 : 1;
        int moved = 0, last = 0;
        for (int i = 1; i <= 48; ++i) {
            struct point out = sample(1280 + ((k & 2) ? 0 : dir * i),
                                      800 + ((k & 2) ? dir * i : 0),
                                      k & 4 ? 60 : 120, 5400, true);
            int p = dir * ((k & 2) ? out.y - 800 : out.x - 1280);
            assert(p >= last && p <= i);
            if (p && !moved) moved = p;
            last = p;
        }
        assert(moved >= 10 && last >= 45);
        if (!first) first = moved;
        assert(first == moved);
    }
    return first;
}

/* One pixel every 66.7 ms at either scan rate. Repeated positions
 * supply timing evidence only. A pause must break a near-threshold drag. */
static int fine_onset(void)
{
    int first = 0;
    for (int mode = 0; mode < 8; ++mode) {
        int hz = (mode & 4) ? 120 : 60, dir = mode & 1 ? -1 : 1;
        int repeat = hz / 15, last = 0, start = 0;
        begin();
        for (int frame = 1; frame <= 40 * repeat; ++frame) {
            int x = (frame + repeat - 1) / repeat;
            struct point out = sample(1280 + ((mode & 2) ? 0 : dir * x),
                                      800 + ((mode & 2) ? dir * x : 0), hz, 5400, true);
            int p = dir * ((mode & 2) ? out.y - 800 : out.x - 1280);
            assert(p >= last && p <= x);
            if (p && !start) start = x;
            last = p;
        }
        assert(last >= 38 && start >= 10);
        if (!first) first = start;
        assert(first == start);

        begin();
        for (int i = 1; i <= 9; ++i)
            assert(sample(1280 + dir * i, 800, hz, 5400, true).x == 1280);
        for (int i = 0; i < hz / 3; ++i)
            assert(sample(1280 + dir * 9, 800, hz, 5400, true).x == 1280);
        for (int i = 10; i <= 11; ++i)
            assert(sample(1280 + dir * i, 800, hz, 5400, true).x == 1280);
        /* Long dwells may not accumulate unrelated small steps. */
        begin();
        for (int i = 0; i <= 14; ++i)
            for (int j = 0; j < hz / 5; ++j)
                assert(sample(1280 + dir * i, 800, hz, 5400, true).x == 1280);
    }
    return first;
}

struct stats {
    unsigned n, stalls, reverse;
    double step2, position2, cross2, lag;
};

/* At most six true steps, even with repeats, must leave the HX filter
 * untouched. Compare Q8 states with the solo-finger path disabled. */
static void staircase_guards(void)
{
    for (int mode = 0; mode < 4; ++mode) {
        int reference[48];
        for (int enabled = 0; enabled <= 1; ++enabled) {
            begin();
            sample(1330, 800, 120, 5400, true);
            for (int i = 0; i < 48; ++i) {
                int x = (i / 2) % 12;
                if (x > 6) x = 12 - x;
                if (mode) {
                    // Interrupt a near-complete run by a pause, weak signal or lateral step.
                    int resume = mode == 1 ? 24 : 13;
                    x = min(i / 2, 6) + min(max(i - resume, 0) / 2, 6);
                }
                sample(1330 + x, 800 + (mode == 3 && i == 13), 120,
                       mode == 2 && i == 13 ? 1100 : 5400, enabled);
                if (!enabled) reference[i] = a.tracks[0].fx;
                else assert(a.tracks[0].fx == reference[i]);
            }
        }
    }
}

/* A one-scan backward glitch at the end of a confirmed run must not
 * enable the turn shortcut. Use identical histories before the glitch. */
static void reversal_guard(void)
{
    for (int sign = -1; sign <= 1; sign += 2) {
        int reference[2];
        for (int enabled = 0; enabled <= 1; ++enabled) {
            begin();
            for (int i = 0; i < 24; ++i)
                sample(1330 + sign * (i / 2), 800, 120, 5400, true);
            for (int i = 0; i < 2; ++i) {
                sample(1330 + sign * (10 + i), 800, 120, 5400, enabled);
                if (!enabled) reference[i] = a.tracks[0].fx;
                else assert(a.tracks[0].fx == reference[i]);
            }
        }
    }
}

/* The first real step following a hold counts even when it happens to
 * cross the pause timeout. Sweep the hold length at each scan rate. */
static unsigned resume_misses(void)
{
    const int rates[] = {40, 60, 120};
    unsigned misses = 0;
    for (int k = 0; k < 12; ++k) {
        int hz = rates[k / 4], sign = (k & 1) ? -1 : 1, vertical = k & 2;
        for (int pause = 10; pause < 42; ++pause) {
            begin();
            struct point out = {0};
            for (int i = -pause; i < 14; ++i) {
                int d = sign * (50 + (i < 0 ? 0 : i / 2 + 1));
                out = sample(1280 + (vertical ? 0 : d), 800 + (vertical ? d : 0),
                             hz, 5400, true);
            }
            misses += (vertical ? out.y - 800 : out.x - 1280) != sign * 57;
        }
    }
    return misses;
}

/* Short strokes can turn before a fast-flick detector fires. Vary the
 * period to put the apex on different phases of the quantized path. */
static void shuttle(struct stats *s)
{
    const int speeds[] = {30, 60, 90, 105, 120};
    for (int k = 0; k < 40; ++k) {
        int hz = k & 1 ? 60 : 120, sign = k & 2 ? -1 : 1, vertical = k & 4;
        for (int period = 12; period <= 24; ++period) {
            begin();
            double x = 50;
            int last = 0;
            for (int i = 0; i < 6 * period; ++i) {
                int dir = (i / period) % 2 ? -1 : 1;
                double step = dir * speeds[k / 8] / (double)hz;
                x += step;
                int raw = (int)lround(sign * x);
                struct point p = sample(1280 + (vertical ? 0 : raw),
                                        800 + (vertical ? raw : 0), hz, 5400, true);
                int out = sign * (vertical ? p.y - 800 : p.x - 1280);
                if (i >= 2 * period && i % period < 4) {
                    double err = x - out, jitter = out - last - step;
                    ++s->n;
                    s->reverse += (out - last) * dir < 0;
                    s->lag += err * dir;
                    s->position2 += err * err;
                    s->step2 += jitter * jitter;
                }
                last = out;
            }
        }
    }
}

/* Known continuous motion, quantized to integer sensor coordinates. After
 * steady travel, reverse at 1200 px/s to exercise the flick handoff. */
static void slow_replay(struct stats *slow, struct stats *turn)
{
    for (int k = 0; k < 16; ++k) {
        int sign = (k & 1) ? -1 : 1, vertical = k & 2, mode = k / 4;
        for (int speed = 15; speed <= 105; speed += 15) {
            begin();
            double x = 50;
            int last = 0;
            for (int i = 0; i < 164; ++i) {
                int hz = mode == 1 || (mode == 2 && (i / 5) % 2) ? 60 :
                         mode == 3 && i % 13 == 0 ? 40 : 120;
                double step = (i >= 160 ? -1200 : speed) / (double)hz;
                if (i) x += step;
                int raw = (int)lround(sign * x);
                struct point p = sample(1280 + (vertical ? 0 : raw),
                                        800 + (vertical ? raw : 0), hz, 5400, true);
                int out = sign * (vertical ? p.y - 800 : p.x - 1280);
                assert(vertical ? p.x == 1280 : p.y == 800);
                assert(i < 160 ? out >= last : out < last);
                if (i >= 64) {
                    struct stats *s = i < 160 ? slow : turn;
                    double err = x - out, jitter = out - last - step;
                    ++s->n;
                    s->lag += step > 0 ? err : -err;
                    s->position2 += err * err;
                    s->step2 += jitter * jitter;
                }
                last = out;
            }
        }
    }
}

static void replay(int speed, struct stats *s)
{
    static const int dx[] = {1, 0, 3, 4}, dy[] = {0, 1, 4, -3};
    for (int k = 0; k < 512; ++k) {
        begin();
        double scale = (k & 2 ? 0.2 : 1.) * (k & 4 ? -1. : 1.);
        double ux = dx[k % 4] * scale, uy = dy[k % 4] * scale;
        int mode = (k / 8) % 4, amplitude = (k / 32) % 4;
        // Measure steady motion separately from the tap/drag transition.
        struct point last = sample(1280 + (int)(50 * ux), 800 + (int)(50 * uy), 120, 5400, true);
        double x = last.x, y = last.y;
        for (int i = 0; i < 88; ++i) {
            unsigned hz = mode == 1 || (mode == 2 && (i / 5) % 2) ? 60 :
                          mode == 3 && (i + k) % 13 == 0 ? 40 : 120;
            double step = (double)speed / hz;
            x += step * ux;
            y += step * uy;
            struct point out = sample((int)lround(x) + noise(amplitude),
                                      (int)lround(y) + noise(amplitude), hz, 5400, true);
            if (i >= 24) {
                double sx = out.x - last.x, sy = out.y - last.y;
                double ex = out.x - x, ey = out.y - y;
                double nx = sx - step * ux, ny = sy - step * uy;
                double cross = ex * uy - ey * ux;
                ++s->n;
                s->stalls += step >= 1 && sx == 0 && sy == 0;
                s->reverse += sx * ux + sy * uy < 0;
                s->step2 += nx * nx + ny * ny;
                s->position2 += ex * ex + ey * ey;
                s->cross2 += cross * cross;
            }
            last = out;
        }
    }
}

int main(void)
{
    guards();
    struct stats hold = {0}, moving = {0};
    replay(0, &hold);
    for (int speed = 120; speed <= 480; speed += 120)
        replay(speed, &moving);
    staircase_guards();
    reversal_guard();
    struct stats slow = {0}, turn = {0};
    slow_replay(&slow, &turn);
    assert(slow.n == 10752 && turn.n == 448);
    struct stats back = {0};
    shuttle(&back);
    assert(back.n == 8320);
    printf("first,fine,n,stalls,reverse,step,position,cross,hold,"
           "slow_lag,slow_step,slow_pos,turn_lag,turn_step,turn_pos,"
           "resume_miss,back_reverse,back_lag,back_step,back_pos\n");
    printf("%d,%d,%u,%u,%u,%.6f,%.6f,%.6f,%.6f,", onset(), fine_onset(), moving.n, moving.stalls,
           moving.reverse, sqrt(moving.step2 / moving.n), sqrt(moving.position2 / moving.n),
           sqrt(moving.cross2 / moving.n), sqrt(hold.step2 / hold.n));
    printf("%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,",
           slow.lag / slow.n, sqrt(slow.step2 / slow.n), sqrt(slow.position2 / slow.n),
           turn.lag / turn.n, sqrt(turn.step2 / turn.n), sqrt(turn.position2 / turn.n));
    printf("%u,%u,%.6f,%.6f,%.6f\n", resume_misses(), back.reverse, back.lag / back.n,
           sqrt(back.step2 / back.n), sqrt(back.position2 / back.n));
    return 0;
}
