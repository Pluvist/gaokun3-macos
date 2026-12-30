// SPDX-License-Identifier: GPL-2.0-only
// Reuse the real tracker setup, sample timing, ID, Q8 bounds and lift checks.
#define main hx_existing_paths
#include "himax_drag_paths.c"
#undef main

// Directions have length five. Truth and observation are independent.
static const struct route {
    const char *name;
    struct point in, out;
} routes[] = {
    {"axial90", {5,0}, {0,5}},
    {"oblique90", {3,4}, {-4,3}},
    {"oblique_axis", {3,4}, {-5,0}},
    {"obtuse", {5,0}, {-4,3}},
    {"acute", {4,3}, {0,5}},
    {"reverse", {3,4}, {-3,-4}},
    {"straight", {3,4}, {3,4}},
    {"fine", {3,4}, {-4,3}},
};

enum { LEAD = 17, TAIL = 12, EARLY = 3 };
struct score {
    unsigned n, wrong, peak, sse, step;
    uint64_t fingerprint;
};

static int rounded(int v)
{
    return (v + (v < 0 ? -10 : 10)) / 20;
}

static void add(struct score *s, struct point out, struct point truth,
                struct point prior_out, struct point prior_truth)
{
    int dx = truth.x-prior_truth.x, dy = truth.y-prior_truth.y;
    int vx = out.x-prior_out.x, vy = out.y-prior_out.y;
    unsigned d = dist2(truth, out);
    ++s->n;
    s->sse += d;
    s->peak = max(s->peak, d);
    s->step += (vx-dx)*(vx-dx) + (vy-dy)*(vy-dy);
    s->wrong += dx*vx + dy*vy < 0;
    s->fingerprint = s->fingerprint * 1000003 + out.x * 1600 + out.y;
}

// Check the visible report in addition to feed()'s internal Q8 bounds. The
// extra report offset must never undo a closer fit on either coordinate.
static struct point observe(struct point p, int dt)
{
    struct point prev;
    const struct hx_track *t = a.tracks;
    bool free = !t->anchored;
    hx_track_report_pos(&a, t, &prev.x, &prev.y);
    struct point out = feed(p, dt, 0);
    int x = (t->fx+128) >> 8, y = (t->fy+128) >> 8;
    assert(out.x >= min(x, p.x) && out.x <= max(x, p.x));
    assert(out.y >= min(y, p.y) && out.y <= max(y, p.y));
    if (free) {
        assert(out.x >= min(prev.x, p.x) && out.x <= max(prev.x, p.x));
        assert(out.y >= min(prev.y, p.y) && out.y <= max(prev.y, p.y));
    }
    return out;
}

static void stroke(const struct route *r, int clock, int o, int amp, int in, int out,
                   int phase, unsigned key, struct score *early, struct score *whole)
{
    // Units are quarter ticks before/after the turn, speeds in pixels per
    // 120 Hz tick. A turn halfway between scans need not coincide with a sample.
    static const int mixed[] = {2,1,3,1,2,1,1,3};
    int dt[LEAD+TAIL], t = -phase;
    for (int i = 0; i < LEAD+TAIL; ++i) {
        dt[i] = clock ? clock : mixed[(i+key)%8];
        if (i < LEAD) t -= 4*dt[i];
    }
    struct point last = {0,0}, prev = {0,0};
    uint32_t seed = 0xc1486fe5u ^ (key*10103u + o*971u + in*313u + out*1237u + phase*271u);
    for (int i = 0; i < LEAD+TAIL; ++i) {
        t += 4*dt[i];
        struct point dir = t <= 0 ? r->in : r->out;
        int speed = t <= 0 ? in : out;
        int u = rounded(dir.x*speed*t), v = rounded(dir.y*speed*t);
        // The fine control leaves the corner at 30 px/s, including repeats.
        if (t > 0 && !out) {
            u = rounded(dir.x*t/4);
            v = rounded(dir.y*t/4);
        }
        struct point truth = map((struct point){u,v}, o, false);
        struct point raw = {truth.x+jitter(&seed, amp), truth.y+jitter(&seed, amp)};
        if (!i) begin((struct point){truth.x-40, truth.y}, dt[i]);
        struct point p = feed(raw, dt[i], 0);
        assert(!a.tracks[0].anchored);
        if (i >= LEAD) {
            add(whole, p, truth, last, prev);
            if (i < LEAD+EARLY) add(early, p, truth, last, prev);
        }
        last = p;
        prev = truth;
    }
    lift();
}

// First 3 clocks are fixed, next 3 vary throughout, final 3 switch to
// variable cadence precisely when the one-pixel correction starts.
static int scan_dt(int clock, int i)
{
    static const int dt[] = {1,2,1,3,2,1,1,2};
    return clock <= 3 ? clock : clock <= 6 ? dt[(i + clock) % 8] : clock - 6;
}

// Fold the primary filter state only. The report must never feed back into
// position or velocity. Signed values have a defined conversion to uint32_t.
static uint64_t state_hash(uint64_t h)
{
    const struct hx_track *t = a.tracks;
    const int state[] = {t->fx, t->fy, t->fvx, t->fvy};
    for (int i = 0; i < 4; ++i) h = h*1000003 + (uint32_t)state[i];
    return h;
}

// Branch on the actual state just before a fine adjustment. A blank must
// hold an assisted report. A new tip with the same slot must not inherit it.
static bool reuse(struct point raw, struct point out)
{
    const struct hx_track *t = a.tracks;
    if (out.x == (t->fx+128)/256 && out.y == (t->fy+128)/256) return false;
    assert(!dist2(feed(raw, 1, 1), out));
    a.fw_finger = false;
    hx_track_contacts(&a, NULL, 0);
    assert(!t->active && a.stats.tracks_lost == 1);
    a.fw_finger = true;
    a.contact_count = 1;
    a.contacts[0].signal_sum = 5400;
    a.track_tap_radius = 0;  // Expose the new filter output immediately.
    struct input_mt_pos next = {raw.x+30, raw.y-30};
    hx_track_contacts(&a, &next, 1);
    assert(t->active && !t->anchored && a.stats.tracks_new == 2);
    hx_track_report_pos(&a, t, &out.x, &out.y);
    assert(out.x == next.x && out.y == next.y);
    return true;
}

static void trim_case(int i, int j, int clock, int o, int n)
{
    const struct point incoming[] = {{3,0},{3,2},{2,4},{4,3},{1,3},{6,0}};
    const struct point outgoing[] = {{0,3},{-3,0},{-4,3},{-3,-2},{0,5},{-2,1},{-1,4},{-5,-1}};
    const struct point correction[] = {{1,0},{-1,0},{0,1},{0,-1}};
    struct point p = {0,0}, last = {0,0}, raw = {0,0}, out = {0,0};
    begin(map((struct point){-40,0}, o, false), scan_dt(clock,0));
    int pos = 0, step = 0;
    uint64_t h = 0;
    for (int k = 0; k < 14+n; ++k) {
        int dt = scan_dt(clock,k);
        struct point v = k < 14 ? incoming[i] : outgoing[j];
        p.x += v.x*dt;
        p.y += v.y*dt;
        raw = map(p, o, false);
        out = observe(raw, dt);
        assert(!a.tracks[0].anchored);
        h = state_hash(h);
        struct point err = {out.x-raw.x, out.y-raw.y};
        if (k >= 14) {
            pos += dist2(raw, out);
            step += dist2(last, err);
        }
        last = err;
    }
    struct hx_algo pivot = a;
    bool assisted = reuse(raw, out);
    for (int d = 0; d < 4; ++d) {
        a = pivot;
        struct point q = p, old = last;
        uint64_t state = h;
        int sse = 0, steps = 0, back = 0, hits = 0;
        for (int k = 0; k < 7; ++k) {
            struct point prev = map(q, o, false);
            q.x += correction[d].x;
            q.y += correction[d].y;
            raw = map(q, o, false);
            int dt = scan_dt(clock > 6 ? clock-3 : clock, 14+n+k);
            out = observe(raw, dt);
            state = state_hash(state);
            struct point err = {out.x-raw.x, out.y-raw.y};
            int error = dist2(out, raw);
            hits |= (!error << k);
            sse += error;
            steps += dist2(old, err);
            back += (out.x-prev.x-old.x)*(raw.x-prev.x) +
                    (out.y-prev.y-old.y)*(raw.y-prev.y) < 0;
            old = err;
        }
        printf("%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%llu,%d\n",
               i,j,clock,o,n,d,pos,step,sse,steps,back,hits,(unsigned long long)state,assisted);
        lift();
    }
}

static void trim(void)
{
    puts("in,out,dt,o,n,dir,turn,step,trim,trimstep,back,hitmask,state,assisted");
    for (int i = 0; i < 6; ++i)
        for (int j = 0; j < 8; ++j)
            for (int clock = 1; clock <= 9; ++clock)
                for (int o = 0; o < 8; ++o)
                    for (int n = 1; n <= 5; ++n)
                        trim_case(i, j, clock, o, n);
}

int main(int argc, char **argv)
{
    assert(gk_hx_state_size() == sizeof(a));
    if (argc == 2 && !strcmp(argv[1], "--trim")) {
        trim();
        return 0;
    }
    assert(argc == 1);
    puts("kind,dt,noise,window,n,sse,step,wrong,peak,fingerprint");
    for (unsigned k = 0; k < sizeof(routes)/sizeof(routes[0]); ++k) {
        const struct route *r = &routes[k];
        for (int clock = 0; clock <= 3; ++clock)
            for (int amp = 0; amp <= 3; amp += amp ? 2 : 1) {
                struct score s[2] = {0};
                for (int o = 0; o < 8; ++o)
                    for (int in = 2; in <= 6; in += 2)
                        for (int out = 1; out <= 5; out += 2)
                            for (int phase = 0; phase <= 2; phase += 2)
                                for (unsigned key = 0; key < (amp ? 4u : 1u); ++key) {
                                    bool fine = !strcmp(r->name, "fine");
                                    if (fine && out != 1) continue;
                                    stroke(r, clock, o, amp, in, fine ? 0 : out, phase, key, s, s+1);
                                }
                for (int w = 0; w < 2; ++w)
                    printf("%s,%d,%d,%d,%u,%u,%u,%u,%u,%llu\n", r->name, clock, amp,
                           w ? TAIL : EARLY, s[w].n, s[w].sse, s[w].step, s[w].wrong,
                           s[w].peak, (unsigned long long)s[w].fingerprint);
            }
    }
    return 0;
}
