// SPDX-License-Identifier: GPL-2.0-only
// Real production HX via the existing centroid and complete-frame fixtures.
#define main himax_paths_main
#include "himax_drag_paths.c"
#undef main

// The existing PianoTouch host checks the actual wire bytes and router counts.
int adjust_submit(const struct GkContact *contact);

static struct point sample(int *dt)
{
    struct point p;
    assert(scanf("%d%d%d", dt, &p.x, &p.y) == 3);
    assert(*dt >= 1 && *dt <= 3);
    return p;
}

static void centroid(int lead, int pause, int score)
{
    struct point last = {1280, 800};
    for (int i = 0; i < lead + pause + score; ++i) {
        int dt;
        struct point raw = sample(&dt);
        if (!i) begin(last, dt);
        last = feed(raw, dt, 0);
        if (i >= lead-1) {
            assert(!a.tracks[0].anchored && a.touch_active);
            printf(" %d %d", last.x, last.y);
        }
    }
    lift();
    printf(" 0 0\n");
}

static void complete(int lead, int pause, int score)
{
    gk_hx_begin(&a);
    struct wire w = {0};
    const int end = lead + pause + score - 3;
    int down = 0, up = 0, last = -1, held = 0;
    for (int i = 0; i < end + 3; ++i) {
        int dt;
        struct point raw = sample(&dt);
        assert(raw.y == 800 && abs(raw.x - 1280) <= 16);
        bool touch = i > 0 && i < end;
        // Preserve the true elapsed interval after a held-only frame.
        w.hz = 120/dt;
        w.skipped = held;
        int n = scan(&w, raw.x-1280, touch, touch);
        assert(n == (i >= 2 && i <= end));
        assert(gk_hx_starting(&a) == (i == 1));
        assert(gk_hx_held_only(&a) == (i == end));
        if (n) {
            int x = adjust_submit(w.contact);
            assert(x == w.contact[0].x);
            if (i == 2) {
                assert(x == 2559 - raw.x && !down);
                down = w.tick;
            }
            if (i == end) {
                assert(last == x && a.tracks[0].missed == 1);
                held = dt;
            } else if (i >= lead-1) {
                assert(!a.tracks[0].anchored);
                printf(" %d %d", 2559-x, 1599-w.contact[0].y);
            }
            last = x;
        } else if (i == end+1) {
            assert(held && !up && adjust_submit(NULL) == last);
            up = w.tick;
            held = 0;
        }
        if (i > end) assert(gk_hx_frame_quiet(&a) && !a.tracks[0].active);
    }
    assert(a.stats.tracks_new == 1 && a.stats.tracks_lost == 1 && down && up > down);
    printf(" %d %d\n", down, up);
}

void retouch_step(bool first, bool final, int mode, int tick, const struct GkContact *tip, bool lift);

static int retouch(void)
{
    enum { IDLE, START, FRESH, HELD, UP };
    int id, count, mode, next = 0;
    while (scanf("%d%d%d", &id, &count, &mode) == 3) {
        assert(id == next++ && count > 0 && mode >= 0 && mode <= 3);
        gk_hx_begin(&a);
        struct wire w = {0};
        int held = 0, last = -1, previous = IDLE;
        printf("%d", id);
        for (int i = 0; i < count; ++i) {
            int dt, state, dx;
            assert(scanf("%d%d%d", &dt, &state, &dx) == 3);
            assert(dt >= 1 && dt <= 3 && abs(dx) <= 16 && state >= IDLE && state <= UP);
            bool present = state == START || state == FRESH;
            w.hz = 120/dt;
            w.skipped = held;
            int n = scan(&w, dx, present, present);
            assert(n == (state == FRESH || state == HELD));
            assert(gk_hx_starting(&a) == (state == START));
            assert(gk_hx_held_only(&a) == (state == HELD));
            if (state == START || previous == START) {
                assert(a.tracks[0].anchored && !a.filter_rate_hz);
                if (n) assert(w.contact[0].x == 1279-dx);
            }
            if (state == HELD) assert(last == w.contact[0].x && a.tracks[0].missed == 1);
            if (state == UP || state == IDLE) assert(gk_hx_frame_quiet(&a));
            if (n) last = w.contact[0].x;
            retouch_step(!i, i == count-1, mode, w.tick, n ? w.contact : NULL, state == UP);
            held = state == HELD ? dt : 0;
            previous = state;
        }
        assert(a.stats.tracks_new == (mode ? 2u : 1u) && a.stats.tracks_lost == a.stats.tracks_new);
    }
    return !(next && feof(stdin));
}

int main(int argc, char **argv)
{
    assert(gk_hx_state_size() == sizeof(a));
    if (argc == 2 && !strcmp(argv[1], "--retouch")) return retouch();
    assert(argc == 1);
    int id, raw, lead, pause, score, next = 0;
    while (scanf("%d%d%d%d%d", &id, &raw, &lead, &pause, &score) == 5) {
        assert(id == next++ && lead == (raw ? 12 : 25) && pause >= 0 && score > 0);
        printf("%d", id);
        if (raw) complete(lead, pause, score);
        else centroid(lead, pause, score);
    }
    return !(next && feof(stdin));
}
