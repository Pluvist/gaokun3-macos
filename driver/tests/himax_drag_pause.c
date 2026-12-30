// SPDX-License-Identifier: GPL-2.0-only
// Reuse the real tracker, tap/lift checks and per-sample Q8 bounds.
#define main himax_paths_main
#include "himax_drag_paths.c"
#undef main

struct score {
    unsigned n, first_wrong, wrong, stalls, first_idle, peak, lag_ticks;
    unsigned long long pos2, step2;
};

static struct score stats[4][3][2];

static int cadence(int mode, int k)
{
    return mode ? mode : 1 + (k * 7 % 11) % 3;
}

static struct point target(int d, int diag, int o)
{
    return map((struct point){d, diag ? (3*d + 2)/5 : 0}, o, false);
}

static struct point observe(struct point p, int dt, uint32_t *seed, int amp)
{
    p.x += jitter(seed, amp);
    p.y += jitter(seed, amp);
    return feed(p, dt, 0);
}

// All branches start with identical contact history, including HX velocity.
static void fork_motion(int o, int diag, int mode, int pause, int amp, int d, int speed,
                        struct point out, uint32_t seed, int sign)
{
    struct score *s = &stats[amp == 4 ? 3 : amp == 3 ? 2 : amp][!pause ? 0 : pause <= 3 ? 1 : 2][sign > 0];
    struct point last = target(d, diag, o);
    bool waiting = true;
    for (int i = 0; i < 6; ++i) {
        int dt = cadence(mode, i + pause + 24);
        d += sign*speed*dt;
        struct point goal = target(d, diag, o);
        // Separate a single restart impulse from continuous sensor noise.
        struct point now = observe(goal, dt, &seed, amp == 4 ? (i ? 0 : 3) : amp);
        int dx = now.x - out.x, dy = now.y - out.y;
        int tx = goal.x - last.x, ty = goal.y - last.y;
        int proj = dx*tx + dy*ty;
        unsigned e = dist2(now, goal);
        ++s->n;
        s->first_wrong += !i && proj < 0;
        s->wrong += proj < 0;
        s->stalls += !dx && !dy;
        s->first_idle += !i && !dx && !dy;
        if (proj > 0) waiting = false;
        if (waiting) s->lag_ticks += dt;
        s->pos2 += e;
        s->step2 += (dx-tx)*(dx-tx) + (dy-ty)*(dy-ty);
        if (e > s->peak) s->peak = e;
        last = goal;
        out = now;
    }
    lift();
}

static void branch(int o, int diag, int mode, int pause, int amp, int d, int speed,
                   struct point out, uint32_t seed)
{
    struct hx_algo saved = a;
    for (int sign = -1; sign <= 1; sign += 2) {
        a = saved;
        fork_motion(o, diag, mode, pause, amp, d, speed, out, seed, sign);
        // Stable final correction, with no further movement before lift.
        // Record exact endpoint hits at each possible release scan.
        for (int size = 1; size <= 3; ++size) {
            a = saved;
            struct point goal = target(d + sign*size, diag, o);
            int mask = 0;
            for (int i = 0; i < 8; ++i) {
                struct point now = feed(goal, cadence(mode, 24 + pause + i), 0);
                if (!dist2(now, goal)) mask |= 1 << i;
            }
            printf("%02x", mask);
            lift();
        }
    }
    a = saved;
}

int main(void)
{
    for (int kind = 0; kind < 4; ++kind) {
        int amp = kind == 3 ? 0 : kind == 2 ? 3 : kind;
        if (kind != 3) printf("fine%d ", amp);
        for (int mode = 0; mode <= 3; ++mode)
        for (int o = 0; o < 8; ++o)
        for (int diag = 0; diag <= 1; ++diag)
        for (int rate = 1; rate <= 4; ++rate)
        for (int key = 0; key < 12; ++key) {
            uint32_t seed = (((key*4 + mode)*8 + o)*2 + diag)*4 + rate;
            int d = 0;
            begin(target(d, diag, o), cadence(mode, 0));
            struct point out = {0};
            for (int i = 0; i < 24; ++i) {
                int dt = cadence(mode, i);
                d += dt*rate;
                out = observe(target(d, diag, o), dt, &seed, amp);
            }
            assert(!a.tracks[0].anchored);
            for (int pause = 0; pause <= 6; ++pause) {
                if (pause)
                    out = observe(target(d, diag, o), cadence(mode, 23+pause), &seed, amp);
                if (kind == 3) {
                    struct hx_algo saved = a;
                    for (int sign = -1; sign <= 1; sign += 2) {
                        fork_motion(o, diag, mode, pause, 4, d, 1 + key%4, out, seed, sign);
                        a = saved;
                    }
                } else {
                    branch(o, diag, mode, pause, amp, d, 1 + key%4, out, seed);
                }
            }
            lift();
        }
        if (kind != 3) putchar('\n');
    }
    puts("noise,pause,dir,n,first_wrong,wrong,first_idle,stalls,lag_ticks,pos2,step2,peak2");
    for (int k = 0; k < 4; ++k)
    for (int p = 0; p < 3; ++p)
    for (int f = 0; f < 2; ++f) {
        struct score s = stats[k][p][f];
        assert(s.n == (p ? 3u : 1u)*4*8*2*4*12*6);
        printf("%s,%s,%s,%u,%u,%u,%u,%u,%u,%llu,%llu,%u\n",
               k == 3 ? "impulse" : k == 2 ? "3" : k ? "1" : "0",
               p == 0 ? "0" : p == 1 ? "1-3" : "4-6", f ? "resume" : "back",
               s.n, s.first_wrong, s.wrong, s.first_idle, s.stalls, s.lag_ticks,
               s.pos2, s.step2, s.peak);
    }
}
