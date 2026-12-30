// SPDX-License-Identifier: GPL-2.0-only
// Synthetic integer centroids, real HX matching, anchoring and position filter.
// Run with himax_drag_paths.py. All timestamps are ticks of a 120 Hz clock.
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "HimaxFrame.h"
#include "hx-algo.h"

#ifdef NDEBUG
#error "HX path replay requires assertions"
#endif

struct point { int x, y; };
enum path { ARC, TURN, REVERSE, EDGE, CLEAN, SKIP, BLANK };
static const char *const names[] = {"arc", "turn", "reverse", "edge", "clean", "skip", "blank"};
static struct hx_algo a;

static int dist2(struct point p, struct point q)
{
    int x = p.x - q.x, y = p.y - q.y;
    return x*x + y*y;
}

// Map a local path into all four corners and both traversal directions.
static struct point map(struct point p, int orientation, bool edge)
{
    if (orientation & 4) swap(p.x, p.y);
    if (!edge) { p.x += 1100; p.y += 600; }
    if (orientation & 1) p.x = 2559 - p.x;
    if (orientation & 2) p.y = 1599 - p.y;
    return p;
}

static struct point path_at(enum path path, int leg, int tick, int span, int size, int orientation)
{
    struct point p;
    if (path == ARC) {
        // sin(k*pi/24), scaled by 10000. Integer rounding is identical across libms.
        static const int sine[] = {0,1305,2588,3827,5000,6088,7071,7934,8660,9239,9659,9914,10000};
        assert(span == 12 && tick <= span);
        p.x = -(size*sine[span-tick] + 5000)/10000;
        p.y = -(size*sine[tick] + 5000)/10000;
        for (int i = 0; i < leg%4; ++i) p = (struct point){-p.y, p.x};
        p.x += size;
        p.y += size;
    } else {
        int d = size*tick/span;
        if (path == REVERSE) {
            p = (struct point){leg%2 ? size-d : d, 0};
        } else {
            const struct point square[] = {{d,0}, {size,d}, {size-d,size}, {0,size-d}};
            p = square[leg%4];
        }
    }
    return map(p, orientation, path == EDGE);
}

static void interval(int ticks)
{
    // All delivered intervals here are 1..6 ticks, or zero before confirmation.
    // A skipped scan must affect the filter cadence as well as the replay clock.
    assert(ticks >= 0 && ticks <= 6);
    unsigned rate = gk_hx_set_interval(&a, (ticks*1000000000ULL + 60)/120);
    assert(rate == (ticks ? 120u/ticks : 0) && (int)rate == a.filter_rate_hz);
}

static struct point feed(struct point p, int ticks, int missed)
{
    const struct hx_track old = a.tracks[0];
    struct input_mt_pos pos = {p.x, p.y};
    assert(p.x >= 0 && p.x <= 2559 && p.y >= 0 && p.y <= 1599);
    interval(ticks);
    a.fw_finger = true;
    a.contact_count = !missed;
    a.contacts[0].signal_sum = missed ? 0 : 5400;
    hx_track_contacts(&a, missed ? NULL : &pos, a.contact_count);
    const struct hx_track *t = a.tracks;
    assert(a.stats.tracks_new == 1 && t->active && !t->palm && !t->debounce);
    assert(t->missed == missed);
    if (!missed) assert(t->x == p.x && t->y == p.y);
    if (t->age >= a.track_start_debounce) a.touch_active = true;
    struct point out;
    hx_track_report_pos(&a, t, &out.x, &out.y);
    assert(out.x >= 0 && out.x <= 2559 && out.y >= 0 && out.y <= 1599);
    if (old.active && !old.anchored) {
        assert(!t->anchored);
        assert(t->fx >= min(old.fx, p.x*256) && t->fx <= max(old.fx, p.x*256));
        assert(t->fy >= min(old.fy, p.y*256) && t->fy <= max(old.fy, p.y*256));
    }
    return out;
}

static void begin(struct point p, int dt)
{
    gk_hx_begin(&a);
    // A real first scan initializes base_mode, which gates firmware-assisted lift.
    u16 idle[HX_PIXELS];
    for (int i = 0; i < HX_PIXELS; ++i) idle[i] = 0x7ffe;
    hx_preprocess_frame(&a, idle);
    assert(a.base_mode && a.baseline_fw_finger);
    for (int i = 0; i < 3; ++i) {
        struct point out = feed(p, a.touch_active ? dt : 0, 0);
        assert(!dist2(out, p) && a.tracks[0].anchored);
    }
    assert(a.touch_active);
}

static void lift(void)
{
    a.fw_finger = false;
    a.contact_count = 0;
    hx_track_contacts(&a, NULL, 0);
    assert(a.tracks[0].active && a.tracks[0].missed == 1);
    hx_track_contacts(&a, NULL, 0);
    assert(!a.tracks[0].active && a.stats.tracks_lost == 1);
}

// "0" alternates 120 and 60 Hz every four ticks, preserving the same geometry.
static int stride(int hz, int tick)
{
    return hz ? 120/hz : 1 + (tick/4)%2;
}

// From rest, a 3 px radius should remain inside tap slop. For 12 px, measure
// delay from the first changed input to the first changed report separately.
static void onset(int hz, int orientation, int radius)
{
    struct point origin = path_at(ARC, 0, 0, 12, radius, orientation);
    begin(origin, stride(hz, 0));
    int input = 0, output = 0, peak = 0, samples = 0;
    for (int tick = 0; tick < 48;) {
        int dt = stride(hz, tick);
        struct point p = path_at(ARC, tick/12, tick%12+dt, 12, radius, orientation);
        struct point out = feed(p, dt, 0);
        tick += dt;
        ++samples;
        if (!input && dist2(p, origin)) input = tick;
        if (!output && dist2(out, origin)) output = tick;
        peak = max(peak, dist2(p, out));
        if (radius == 3) assert(!output && a.tracks[0].anchored);
    }
    assert(input && (radius == 3 || (output >= input && !a.tracks[0].anchored)));
    if (radius == 12)
        printf("onset,%d,%d,12,0,0,%d,0,%d,%d,%d,1\n", hz, orientation,
               samples, peak, peak, output-input);
    lift();
}

// Compare first crossings of the perpendicular bisector of each leg. This also
// works on quarter circles and reversals, without dividing error by speed.
static bool crossed(struct point p, struct point from, struct point to)
{
    return dist2(p, to) <= dist2(p, from);
}

static void trace(enum path path, int hz, int orientation, int size, int phase, int width)
{
    int span = path == ARC ? 12 : (path == TURN || path == REVERSE) ? 8 : 16;
    struct point out = path_at(path, 0, 0, span, size, orientation);
    struct point lead = {out.x < 1280 ? out.x+40 : out.x-40, out.y};
    begin(lead, stride(hz, 0));
    // Unlock, then settle for 200 ms. Do not score the artificial 40 px jump
    // or let its velocity determine the first measured quarter circle.
    struct point first = feed(out, stride(hz, 0), 0);
    assert(!a.tracks[0].anchored && !dist2(first, out));
    for (int tick = 0; tick < 24;) {
        int dt = stride(hz, tick);
        struct point held = feed(out, dt, 0);
        assert(!a.tracks[0].anchored && !dist2(held, out));
        tick += dt;
    }
    int samples = 0, missing = 0, peak = 0, fresh = 0, lag = 0, elapsed = 0;
    for (int leg = 0; leg < 8; ++leg) {
        struct point from = path_at(path, leg, 0, span, size, orientation);
        struct point to = path_at(path, leg, span, span, size, orientation);
        assert(!crossed(out, from, to));
        int input = 0, output = 0, lost = 0;
        int resumed = 0;
        for (int t = 0; t < span;) {
            int dt = stride(hz, leg*span + t);
            t += dt;
            elapsed += dt;
            struct point p = path_at(path, leg, t, span, size, orientation);
            bool gap = t >= phase && lost < width;
            ++samples;
            if (gap) { ++lost; ++missing; }
            // A skipped scan contributes elapsed time to the next update. An
            // empty detection still runs HX and must hold the previous report.
            if (!gap || path == BLANK) {
                struct point prev = out;
                out = feed(p, elapsed, gap ? lost : 0);
                elapsed = 0;
                if (gap) assert(!dist2(out, prev));
                if (lost && !gap && !resumed) {
                    // All gap legs here move steadily along one axis. A
                    // stale report can be past the midpoint already.
                    resumed = t;
                    assert((out.x-prev.x)*(to.x-from.x) + (out.y-prev.y)*(to.y-from.y) > 0);
                }
            }
            int err = dist2(p, out);
            peak = max(peak, err);
            if (!gap) fresh = max(fresh, err);
            if (!input && crossed(p, from, to)) input = t;
            if (!output && crossed(out, from, to)) output = t;
        }
        assert(lost == width && !elapsed && input && output >= input);
        // Separate the wait for a fresh detection from lag after it arrives.
        // If the input crossed before the gap, the first fresh report must
        // already be across. For a crossing in the gap or on return, allow
        // at most two more 120 Hz ticks. Keep scoring total lag as before.
        if (width) {
            assert(resumed);
            if (input < phase) assert(output <= resumed);
            else if (input <= resumed) assert(output <= resumed + 2);
        }
        lag = max(lag, output-input);
    }
    lift();
    printf("%s,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,8\n", names[path], hz, orientation,
           size, phase, width, samples, missing, peak, fresh, lag);
}

// Send complete frames through the same baseline, peak extraction, tracking
// and rotation as the board. The two columns have constant combined signal.
// Moving 96 of 4096 counts per row moves the centroid by 6 Q8 units = 1 px.
struct wire {
    int hz, tick, seq, skipped;
    uint64_t digest;
    struct GkContact contact[10];
};

static int scan(struct wire *w, int dx, bool present, bool hint)
{
    enum { FW = 2 + HX_PIXELS };
    uint16_t frame[5132/2] = {0xa55a};
    for (int i = 2; i < FW; ++i) frame[i] = 0x7ffe;
    if (present) {
        for (int i = 0; i < 4; ++i)
            frame[2 + (19+i/2)*HX_COLS + 29+i%2] += 2048 + (i%2 ? 96 : -96)*dx;
    }
    frame[FW+9] = ++w->seq;
    frame[FW+54] = frame[FW+55] = hint ? 0 : 0xffff;
    for (int i = 2; i < FW+128; ++i) frame[1] -= frame[i];
    uint64_t digest;
    int rc = gk_hx_frame_hash(frame, sizeof(frame), &digest);
    assert(!rc && digest != w->digest);
    w->digest = digest;
    int dt = stride(w->hz, w->tick);
    w->tick += dt;
    interval(a.touch_active ? dt + w->skipped : 0);
    w->skipped = 0;
    int n = gk_hx_decode(&a, frame, sizeof(frame), w->contact);
    assert(a.fw_finger == hint && a.contact_count == present);
    assert(n == 0 || (n == 1 && !w->contact[0].palm && w->contact[0].id == 1 &&
                      w->contact[0].y == 799));
    assert(a.touch_active == (n == 1));
    if (present) {
        const struct hx_track *t = a.tracks;
        assert(t->active && !t->missed && t->x == 1280+dx && t->y == 800);
    }
    return n;
}

// Replay the first 16 px leg at 60 Hz through the full frame decoder.
// Input reaches the midpoint at tick 8. The report can still be short
// at tick 10. Extend the leg for the three/four blank lifetime boundary
// after unlocking. A skipped scan only advances the clock.
static void resume_leg(int dir, int width, bool blank)
{
    struct wire w = {.hz = 60};
    gk_hx_begin(&a);
    assert(!scan(&w, 0, false, false));
    for (int i = 0; i < 3; ++i) assert(scan(&w, dir*16, true, true) == !!i);
    for (int i = 0; i < 13; ++i) {
        assert(scan(&w, -dir*8, true, true) == 1);
        assert(!a.tracks[0].anchored && w.contact[0].x == 1279 + dir*8);
    }
    int start = w.tick;
    for (int t = 2; t <= 10; t += 2) assert(scan(&w, dir*(t-8), true, true) == 1);
    int prior = w.contact[0].x;
    assert(dir*(1279-prior) >= -1 && dir*(1279-prior) <= 2);
    for (int i = 1; i <= width; ++i) {
        if (blank) {
            int n = scan(&w, 0, false, true);
            if (i <= 3)
                assert(n == 1 && a.tracks[0].missed == i && w.contact[0].x == prior);
            else
                assert(!n && !a.tracks[0].active && !gk_hx_starting(&a));
        } else {
            w.tick += 2;
            w.skipped += 2;
        }
    }
    int resume = 12 + 2*width, dx = dir*(resume-8);
    int n = scan(&w, dx, true, true);
    assert(w.tick-start == resume);
    if (blank && width == 4) {
        // Reusing the slot must not carry motion or confirmation across UP.
        assert(!n && gk_hx_starting(&a) && !a.filter_rate_hz);
        assert(a.stats.tracks_lost == 1 && a.stats.tracks_new == 2);
        assert(scan(&w, dx, true, true) == 1 && w.contact[0].x == 1279-dx);
        assert(scan(&w, dx-dir, true, true) == 1 && w.contact[0].x == 1279-dx);
        assert(a.tracks[0].anchored);
    } else {
        assert(n == 1 && a.stats.tracks_new == 1 && !a.tracks[0].anchored);
        assert(a.filter_rate_hz == (blank ? 60 : 60/(width+1)));
        int reported = dir*(1279-w.contact[0].x);
        assert(reported >= 0 && dir*(prior-w.contact[0].x) > 0);
        // Peak residuals on this noiseless stroke, in panel pixels.
        assert(reported <= resume-8 && resume-8-reported <= (blank ? 4 : 2));
    }
    assert(scan(&w, 0, false, false) == 1 && a.tracks[0].missed == 1);
    assert(!scan(&w, 0, false, false) && a.stats.tracks_lost == a.stats.tracks_new);
}

// Interrupt a 1 px/scan stroke exactly one pixel before drag unlock. With
// firmware still indicating a finger, three empty scans retain the old slot.
// Four must end it. The next DOWN must qualify again even if the ID is reused.
static void boundary(int hz, int dir, int gap)
{
    struct wire w = {.hz = hz};
    gk_hx_begin(&a);
    int n = scan(&w, 0, false, false);
    assert(!n);
    for (int i = 0; i < 3; ++i) {
        n = scan(&w, 0, true, true);
        assert(n == !!i && (!n || w.contact[0].x == 1279));
    }
    int first = -1, lag = -1, start = 0, peak = 0, previous = 0;
    for (int x = 1; x <= 16; ++x) {
        if (x == 10) {
            for (int j = 1; j <= gap; ++j) {
                n = scan(&w, 0, false, true);
                if (j <= 3) {
                    assert(n == 1 && w.contact[0].x == 1279 && a.tracks[0].missed == j);
                } else {
                    assert(!n && !a.tracks[0].active && !gk_hx_starting(&a));
                }
            }
        }
        n = scan(&w, dir*x, true, true);
        if (x == 1) start = w.tick;
        bool restart = gap == 4 && x >= 10;
        assert(a.stats.tracks_new == (restart ? 2u : 1u));
        if (restart && x == 10) {
            assert(!n && gk_hx_starting(&a));
            continue;
        }
        assert(n == 1);
        int reported = dir*(1279 - w.contact[0].x);
        assert(reported >= previous && reported <= x);
        previous = reported;
        if (restart) assert(reported == 10 && a.tracks[0].anchored);
        else if (first < 0 && reported) {
            assert(reported == x && !a.tracks[0].anchored);
            first = x;
            lag = w.tick-start;
        }
        peak = max(peak, x-reported);
    }
    n = scan(&w, 0, false, false);
    assert(n == 1 && a.tracks[0].missed == 1);
    n = scan(&w, 0, false, false);
    assert(!n && !a.tracks[0].active && a.stats.tracks_lost == a.stats.tracks_new);
    printf("%d,%d,%d,%d,%d,%d,%d\n", hz, dir, gap, w.seq, first, lag, peak);
}

// Score the noiseless, rounded pixel target. Noise affects only the observations
// sent to HX. Keep exact integer squared-error histograms for pooled quantiles.
enum { DIAGONAL, FAST, SLOW, FAST_TURN, SLOW_TURN, GROUPS };
static unsigned counts[GROUPS][4096];

static int jitter(uint32_t *seed, int amplitude)
{
    *seed = *seed*1664525u + 1013904223u;
    return (int)((*seed >> 8) % (2*amplitude+1)) - amplitude;
}

static void noisy(int hz, int amplitude, int size, int orientation, int key, int span)
{
    uint32_t seed = 0x17b92d41u + 257u*orientation + 7919u*key;
    struct point origin = map((struct point){0,0}, orientation, false);
    begin(map((struct point){-24,-32}, orientation, false), stride(hz, 0));
    for (int tick = 0; tick < 24;) {
        int dt = stride(hz, tick);
        struct point p = feed(origin, dt, 0);
        assert(!dist2(p, origin) && !a.tracks[0].anchored);
        tick += dt;
    }
    // Both runs share the entire outgoing stroke. Count that prefix only
    // once. Retract 2/3 of local X and 1/4 of local Y at unequal speeds.
    for (int tick = 0; tick < 48+span;) {
        int dt = stride(hz, tick);
        tick += dt;
        int back = tick-48;
        int x = back <= 0 ? (3*size*tick+24)/48 : 3*size-(2*size*back+span/2)/span;
        int y = back <= 0 ? (4*size*tick+24)/48 : 4*size-(size*back+span/2)/span;
        struct point target = map((struct point){x,y}, orientation, false);
        struct point raw = target;
        raw.x += jitter(&seed, amplitude);
        raw.y += jitter(&seed, amplitude);
        struct point out = feed(raw, dt, 0);
        int d = dist2(out, target);
        assert(d < 4096);
        if (back <= 0) {
            if (span == 8) ++counts[DIAGONAL][d];
        } else {
            ++counts[span == 8 ? FAST : SLOW][d];
            if (back <= 4) ++counts[span == 8 ? FAST_TURN : SLOW_TURN][d];
        }
    }
    lift();
}

static void tails(void)
{
    const char *const phases[] = {"diagonal", "fast", "slow", "fast_turn", "slow_turn"};
    puts("path,hz,amplitude,size,error2,n");
    for (int hz = 0; hz <= 120; hz += 60) {
        for (int amp = 0; amp <= 3; amp += amp ? 2 : 1) {
            for (int size = 10; size <= 40; size *= 4) {
                memset(counts, 0, sizeof(counts));
                for (int o = 0; o < 8; ++o) {
                    for (int key = 0; key < 16; ++key) {
                        noisy(hz, amp, size, o, key, 8);
                        noisy(hz, amp, size, o, key, 32);
                    }
                }
                for (int g = 0; g < GROUPS; ++g)
                    for (int d = 0; d < 4096; ++d)
                        if (counts[g][d])
                            printf("%s,%d,%d,%d,%d,%u\n", phases[g], hz, amp, size, d, counts[g][d]);
            }
        }
    }
}

int main(int argc, char **argv)
{
    assert(gk_hx_state_size() == sizeof(a));
    if (argc == 2 && !strcmp(argv[1], "--tails")) {
        tails();
        return 0;
    }
    if (argc == 2 && !strcmp(argv[1], "--raw")) {
        puts("hz,dir,gap,frames,first_px,ticks,peak_px");
        for (int hz = 0; hz <= 120; hz += 60)
            for (int dir = -1; dir <= 1; dir += 2)
                for (int gap = 0; gap <= 4; ++gap) boundary(hz, dir, gap);
        return 0;
    }
    assert(argc == 1);
    for (int dir = -1; dir <= 1; dir += 2)
        for (int width = 1; width <= 4; ++width) {
            if (width <= 2) resume_leg(dir, width, false);
            resume_leg(dir, width, true);
        }
    puts("path,hz,orientation,size,phase,width,n,missing,peak2,fresh2,ticks,events");
    for (int hz = 0; hz <= 120; hz += 60) {
        for (int o = 0; o < 8; ++o) {
            onset(hz, o, 3);
            onset(hz, o, 12);
            for (int r = 3; r <= 12; r *= 2) trace(ARC, hz, o, r, 0, 0);
            const int sizes[] = {48, 96, 200};
            for (int i = 0; i < 3; ++i) {
                trace(TURN, hz, o, sizes[i], 0, 0);
                trace(REVERSE, hz, o, sizes[i], 0, 0);
            }
            for (int size = 48; size <= 96; size *= 2) trace(EDGE, hz, o, size, 0, 0);
            for (int size = 16; size <= 48; size += 32) {
                trace(CLEAN, hz, o, size, 0, 0);
                const int phases[] = {2, 6, 8, 12};
                for (int i = 0; i < 4; ++i)
                    for (int width = 1; width <= 2; ++width) {
                        trace(SKIP, hz, o, size, phases[i], width);
                        trace(BLANK, hz, o, size, phases[i], width);
                    }
            }
        }
    }
    return 0;
}
