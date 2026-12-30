// SPDX-License-Identifier: GPL-2.0-only
// Deliberate small two-axis corrections after a drag, through real HX and HID.
#define main himax_paths_main
#include "himax_drag_paths.c"
#undef main

// himax_edge_adjust.cpp verifies both coordinates on accepted MOVE and UP,
// exactly one DOWN and UP, no cancels and an idle router after each path.
int adjust_submit(const struct GkContact *contact);

enum stage { FIRST, TIP, HELD, UP };

static struct point emit(struct wire *w, struct point p, enum stage stage)
{
    // The 8192-count, four-cell footprint from himax_edge_adjust.c, with
    // both signed coordinates free and the actual interval on held frames.
    enum { FW = 2 + HX_PIXELS };
    uint16_t frame[5132/2] = {0xa55a};
    bool present = stage == FIRST || stage == TIP;
    for (int i = 2; i < FW; ++i) frame[i] = 0x7ffe;
    if (present) {
        int dy = 16*((32*p.y + (p.y > 0 ? 4 : 0))/5);
        for (int i = 0; i < 4; ++i) {
            int value = 2048 + (i%2 ? 96 : -96)*p.x + (i/2 ? dy : -dy);
            assert(value > 0);
            frame[2 + (19+i/2)*HX_COLS + 29+i%2] += value;
        }
    } else {
        frame[FW+54] = frame[FW+55] = 0xffff;
    }
    frame[FW+9] = ++w->seq;
    for (int i = 2; i < FW+128; ++i) frame[1] -= frame[i];
    uint64_t digest;
    assert(!gk_hx_frame_hash(frame, sizeof(frame), &digest) && digest != w->digest);
    w->digest = digest;
    struct hx_track *t = a.tracks;
    const struct hx_track old = *t;
    interval(a.touch_active ? (stage == UP ? 2 : 1)*120/w->hz : 0);
    int n = gk_hx_decode(&a, frame, sizeof(frame), w->contact);
    assert(n == (stage == TIP || stage == HELD));
    assert(a.fw_finger == present && a.contact_count == present);
    assert(gk_hx_starting(&a) == (stage == FIRST));
    assert(gk_hx_held_only(&a) == (stage == HELD));
    assert(a.stats.tracks_new == 1 && a.touch_active == (n == 1));
    if (present) {
        assert(t->active && !t->missed && t->x == 1280+p.x && t->y == 800+p.y);
        if (old.active && !old.anchored) {
            assert(!t->anchored);
            assert(t->fx >= min(old.fx, t->x*256) && t->fx <= max(old.fx, t->x*256));
            assert(t->fy >= min(old.fy, t->y*256) && t->fy <= max(old.fy, t->y*256));
        }
    }
    if (stage == UP) {
        assert(!t->active && a.stats.tracks_lost == 1 && gk_hx_frame_quiet(&a));
        assert(adjust_submit(NULL) == 1279-p.x);
    }
    if (!n) return (struct point){0, 0};
    assert(adjust_submit(w->contact) == w->contact[0].x);
    struct point out = {1279-w->contact[0].x, 799-w->contact[0].y};
    if (stage == HELD) assert(!dist2(p, out) && t->missed == 1);
    return out;
}

static struct point rotate(int o, int x, int y)
{
    if (o & 1) x = -x;
    if (o & 2) swap(x, y);
    return (struct point){x, y};
}

static void path(int hz, int o, int pause, int x, int y, int width, bool tap)
{
    struct wire w = {.hz = hz};
    gk_hx_begin(&a);
    assert(!scan(&w, 0, false, false));
    struct point zero = {0, 0}, start = rotate(o, tap ? 0 : 12, 0);
    emit(&w, start, FIRST);
    for (int i = 0; i < 2; ++i) assert(!dist2(emit(&w, start, TIP), start));
    if (!tap) {
        // Clear the tap guard, settle, then move toward the central cell.
        for (int i = 0; i < 8; ++i) emit(&w, rotate(o, -12, 0), TIP);
        for (int d = -10; d <= 0; d += 2) emit(&w, rotate(o, d, 0), TIP);
        assert(!a.tracks[0].anchored);
    }
    for (int i = 0; i < pause; ++i) emit(&w, zero, TIP);
    struct point goal = rotate(o, x, y), last = zero;
    for (int i = 0; i < width; ++i) {
        last = emit(&w, goal, TIP);
        if (tap) assert(a.tracks[0].anchored && !dist2(last, zero));
    }
    emit(&w, last, HELD);
    emit(&w, last, UP);
    if (!tap)
        printf("%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n", hz, o, pause, x, y, width,
               goal.x, goal.y, last.x, last.y);
}

int main(void)
{
    assert(gk_hx_state_size() == sizeof(a));
    puts("hz,orientation,pause,along,across,width,goal_x,goal_y,up_x,up_y");
    for (int dt = 1; dt <= 3; ++dt)
    for (int x = -3; x <= 3; ++x)
    for (int y = -3; y <= 3; ++y) {
        path(120/dt, 0, 0, x, y, 1, true);
        for (int o = 0; o < 4; ++o)
        for (int pause = 0; pause <= 6; ++pause)
        for (int width = 1; width <= 6; ++width)
            path(120/dt, o, pause, x, y, width, false);
    }
}
