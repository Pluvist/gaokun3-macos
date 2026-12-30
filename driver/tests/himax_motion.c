// SPDX-License-Identifier: GPL-2.0-only
// Host metrics only. Feed known centroids to the actual generated tracker.
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "HimaxFrame.h"
#include "hx-algo.h"

static struct hx_algo algo;
static unsigned seed;
static int noise(int bound)
{
    seed = seed * 1664525u + 1013904223u;
    return (int)((seed >> 8) % (2 * bound + 1)) - bound;
}

struct sample { int x, y; };
struct stats {
    unsigned n;
    double pos, step, cross, worst, along;
};

static struct sample feed(int x, int y, int hz, int signal)
{
    const struct hx_track old = algo.tracks[0];
    struct input_mt_pos det = { x, y };
    unsigned rate = gk_hx_set_interval(&algo, hz ? (1000000000ULL + hz / 2) / hz : 0);
    assert(rate == (unsigned)hz);
    algo.contact_count = 1;
    algo.contacts[0].signal_sum = signal;
    hx_track_contacts(&algo, &det, 1);
    struct hx_track *t = algo.tracks;
    assert(t->active && t->x == x && t->y == y && !t->missed && !t->palm);
    assert(algo.stats.tracks_new == 1 && !t->debounce);
    if (t->age >= algo.track_start_debounce)
        algo.touch_active = true;
    struct sample p;
    hx_track_report_pos(&algo, t, &p.x, &p.y);
    if (old.active && !old.anchored) {
        assert(t->fx >= min(old.fx, x * 256) && t->fx <= max(old.fx, x * 256));
        assert(t->fy >= min(old.fy, y * 256) && t->fy <= max(old.fy, y * 256));
    }
    return p;
}

static void begin(int x, int y)
{
    gk_hx_begin(&algo);
    for (int i = 0; i < 2; i++) {
        struct sample p = feed(x, y, 0, 5000);
        assert(algo.tracks[0].anchored && p.x == x && p.y == y);
    }
}

static void taps(void)
{
    for (int sign = -1; sign <= 1; sign += 2) {
        begin(900, 700);
        for (int i = 0; i < 50; i++) {
            struct sample p = feed(900 + noise(4), 700 + noise(4), 60 + i%2*60, 5000);
            assert(algo.tracks[0].anchored && p.x == 900 && p.y == 700);
        }
        // A collapsing contact may slide beyond the normal radius.
        struct sample p = feed(900 + 43 * sign, 700, 30, 1000);
        assert(algo.tracks[0].anchored && p.x == 900 && p.y == 700);
        begin(800, 700);
        for (int i = 1; i <= 21; i++) {
            p = feed(800 + sign*i, 700, 120, 5000);
            assert(algo.tracks[0].anchored == (i <= 20));
            assert(p.x == (i <= 20 ? 800 : 800 + sign*i) && p.y == 700);
        }
        // A missing detection holds the last report until reacquisition.
        algo.fw_finger = true;
        algo.contact_count = 0;
        for (int i = 1; i <= 3; i++) {
            hx_track_contacts(&algo, NULL, 0);
            assert(algo.tracks[0].active && algo.tracks[0].missed == i);
            hx_track_report_pos(&algo, algo.tracks, &p.x, &p.y);
            assert(p.x == 800 + 21*sign && p.y == 700);
        }
        feed(800 + 25*sign, 700, 120, 5000);
        algo.track_filter_mincutoff = 0;
        p = feed(800, 700, 120, 5000);
        assert(p.x == 800 && p.y == 700 && !algo.tracks[0].fvx && !algo.tracks[0].fvy);
    }
}

static void measure(struct stats *s, double ex, double ey, double dx, double dy,
                    double ux, double uy)
{
    const double err = ex*ex + ey*ey, perpendicular = ey*ux - ex*uy;
    s->pos += err;
    s->step += dx*dx + dy*dy;
    s->cross += perpendicular * perpendicular;
    s->along += ex*ux + ey*uy;
    if (err > s->worst) s->worst = err;
    s->n++;
}

static void emit(const char *name, const char *mode, int jitter, int speed, struct stats s)
{
    assert(s.n);
    printf("%s,%s,%d,%d,%u,%.6f,%.6f,%.6f,%.6f,%.6f\n",
           name, mode, jitter, speed, s.n, sqrt(s.pos/s.n), sqrt(s.step/s.n),
           sqrt(s.cross/s.n), sqrt(s.worst), -s.along/s.n);
}

// A negative speed means a triangle wave. The designated turn sample
// is one accepted scan past the apex. Cadence transitions are explicit.
static void run(int speed, int amplitude, int mode)
{
    const char *cadence[] = {"120", "60", "switch", "gap"};
    struct stats whole = {0}, event = {0}, turn = {0};
    const int dx[] = {1, 0, 3, -4}, dy[] = {0, 1, 4, 3};
    seed = 0x145c009u;
    for (int k = 0; k < 128; k++) {
        double ux = dx[k%4] / (k%4 < 2 ? 1.0 : 5.0);
        double uy = dy[k%4] / (k%4 < 2 ? 1.0 : 5.0);
        if (k & 4) { ux = -ux; uy = -uy; }
        double x = 1280, y = 800, ex = 0, ey = 0;
        begin(1280 - (int)(40 * ux), 800 - (int)(40 * uy));
        algo.fw_finger = true;
        struct sample p = feed(1280, 800, 120, 5000);
        assert(!algo.tracks[0].anchored && p.x == 1280 && p.y == 800);
        int last = 120;
        for (int i = 0; i < 192; i++) {
            int hz = 120;
            if (mode == 1) hz = 60;
            if (mode == 2 && ((i + k) / 7) % 2) hz = 60;
            if (mode == 3 && (i + k) % 13 == 0) hz = 40;
            const int dir = (i / 8) % 2 ? -1 : 1;
            double step = speed < 0 ? -speed * dir / (double)hz : speed / (double)hz;
            x += ux * step;
            y += uy * step;
            assert(x > 0 && x < 2560 && y > 0 && y < 1600);
            p = feed((int)lround(x) + noise(amplitude), (int)lround(y) + noise(amplitude), hz, 5000);
            double nx = p.x - x, ny = p.y - y;
            if (i >= 32) {
                measure(&whole, nx, ny, nx-ex, ny-ey, ux, uy);
                if ((mode == 2 && hz != last) || (mode == 3 && hz == 40))
                    measure(&event, nx, ny, nx-ex, ny-ey, ux, uy);
                if (speed < 0 && i % 8 == 0)
                    measure(&turn, nx, ny, nx-ex, ny-ey, ux*dir, uy*dir);
            }
            ex = nx; ey = ny; last = hz;
        }
    }
    emit(speed < 0 ? "zigzag" : speed ? "drag" : "hold", cadence[mode], amplitude, speed, whole);
    if (turn.n) emit("turn", cadence[mode], amplitude, speed, turn);
    if (event.n) emit("change", cadence[mode], amplitude, speed, event);
}

static void corner_and_stop(void)
{
    struct stats corner = {0}, stop = {0};
    seed = 0x941f223u;
    for (int k = 0; k < 512; k++) {
        int x = 1200, y = 700, sx = (k&1) ? 1 : -1, sy = (k&2) ? 1 : -1;
        int hz = (k&4) ? 60 : 120;
        int v = (k&8) ? 2400 : 1200;
        double ex = 0, ey = 0;
        begin(x - 40*sx, y);
        algo.fw_finger = true;
        feed(x, y, hz, 5000);
        for (int i = 0; i < 72; i++) {
            if (i < 10) x += sx * v/hz;
            else if (i < 20) y += sy * v/hz;
            struct sample p = feed(x+noise(2), y+noise(2), hz, 5000);
            double nx = p.x-x, ny = p.y-y;
            if (i >= 10 && i < 13) measure(&corner, nx, ny, nx-ex, ny-ey, 0, sy);
            if (i >= 20 && i < 28) measure(&stop, nx, ny, nx-ex, ny-ey, 0, sy);
            ex = nx;
            ey = ny;
        }
    }
    emit("corner", "both", 2, 0, corner);
    emit("stop", "both", 2, 0, stop);
}

int main(void)
{
    assert(gk_hx_state_size() == sizeof(algo));
    taps();
    puts("track,cadence,noise,speed,n,rmse,step_rmse,cross_rmse,max,lag");
    corner_and_stop();
    const int v[] = {0, 30, 60, 120, 210, -1200, -2400, -3000};
    for (int i = 0; i < 4; i++)
        for (unsigned j = 0; j < sizeof(v)/sizeof(v[0]); j++)
            for (int a = 0; a <= 3; a++)
                run(v[j], a, i);
    return 0;
}
