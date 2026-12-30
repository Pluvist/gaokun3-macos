// SPDX-License-Identifier: GPL-2.0-only
// Reuse the existing interval, contact, continuity, Q8 bounds and lift checks.
#define main himax_paths_main
#include "himax_drag_paths.c"
#undef main

enum { LEAD = 96, POST = 16 };

#ifdef HX_ADJUST_HID
// NULL sends UP. The result is the last X decoded from accepted HID bytes.
int adjust_submit(const struct GkContact *contact);
#endif

// Local X points in from the edge. Local Y runs along it.
static struct point local(struct point p, int o)
{
    if (o & 1) p.x = 2559 - p.x;
    if (o & 2) p.y = 1599 - p.y;
    if (o & 4) swap(p.x, p.y);
    return p;
}

// Speed units are half-pixels per 120 Hz tick. For step and return, after
// instead specifies a pixel displacement. A pulse occupies the last width
// scans of the lead and returns on the first post-event scan.
static void measure(const char *kind, int hz, int o, int speed, int after, int width)
{
    struct point origin = {0, 320};
    begin(map(origin, o, true), stride(hz, 0));
    int tick = 0, scans = 0;
    while (tick < LEAD) {
        tick += stride(hz, tick);
        ++scans;
    }
    assert(tick == LEAD);
    struct point out = origin;
    tick = 0;
    for (int i = 0; i < scans; ++i) {
        int dt = stride(hz, tick);
        tick += dt;
        struct point p = {i >= scans-width ? after : 0, origin.y + speed*tick/2};
        out = local(feed(map(p, o, true), dt, 0), o);
    }
    assert(!a.tracks[0].anchored && a.touch_active);
    int y = origin.y + speed*LEAD/2;
    printf("%s,%d,%d,%d,%d,%d,%d,%d", kind, hz, o, speed, after, width, out.x, out.y-y);
    for (int i = 0; i < POST; ++i) {
        int dt = stride(hz, tick);
        tick += dt;
        int t = tick - LEAD;
        struct point p = {0, y + speed*t/2};
        if (!strcmp(kind, "step")) p.x = after;
        else if (!strcmp(kind, "return")) p.x = 0;
        else if (!strcmp(kind, "reverse")) p.y = y - after*t/2;
        else if (!strcmp(kind, "stop")) p.y = y;
        else {
            assert(!strcmp(kind, "corner"));
            p.x = after*t/2;
            p.y = y;
        }
        out = local(feed(map(p, o, true), dt, 0), o);
        assert(!a.tracks[0].anchored && a.touch_active);
        printf(",%d,%d,%d", t, out.x-p.x, out.y-p.y);
    }
    putchar('\n');
    lift();
}

// Keep total signal at 8192 counts. Choose integer Q8 grid shifts which
// decode to exactly (1280+x, 800+y) under HX's /6 and *5/32 conversions.
static struct point decode_adjust(struct wire *w, int x, int y, int expected)
{
    enum { FW = 2 + HX_PIXELS };
    uint16_t frame[5132/2] = {0xa55a};
    for (int i = 2; i < FW; ++i) frame[i] = 0x7ffe;
    int dy = 16*((32*y + (y > 0 ? 4 : 0))/5);
    for (int i = 0; i < 4; ++i) {
        int value = 2048 + (i%2 ? 96 : -96)*x + (i/2 ? dy : -dy);
        assert(value > 0);
        frame[2 + (19+i/2)*HX_COLS + 29+i%2] += value;
    }
    frame[FW+9] = ++w->seq;
    for (int i = 2; i < FW+128; ++i) frame[1] -= frame[i];
    uint64_t digest;
    assert(!gk_hx_frame_hash(frame, sizeof(frame), &digest) && digest != w->digest);
    w->digest = digest;
    interval(a.touch_active ? 1 : 0);
    assert(gk_hx_decode(&a, frame, sizeof(frame), w->contact) == expected);
    const struct hx_track *t = a.tracks;
    assert(a.contact_count == 1 && a.stats.tracks_new == 1 && t->active && !t->missed);
    assert(t->x == 1280+x && t->y == 800+y);
    if (!expected) return (struct point){0, 0};
    assert(w->contact[0].id == 1 && !w->contact[0].palm);
#ifdef HX_ADJUST_HID
    assert(adjust_submit(w->contact) == w->contact[0].x);
#endif
    return (struct point){1279-w->contact[0].x, 799-w->contact[0].y};
}

// The first empty scan holds the old tip. The second ends the contact.
// Hold time counts toward the interval since the last fresh detection.
static int release_adjust(struct wire *w)
{
    enum { FW = 2 + HX_PIXELS };
    const struct GkContact last = w->contact[0];
    int x = last.x;
    for (int missed = 1; missed <= 2; ++missed) {
        uint16_t frame[5132/2] = {0xa55a};
        for (int i = 2; i < FW; ++i) frame[i] = 0x7ffe;
        frame[FW+9] = ++w->seq;
        frame[FW+54] = frame[FW+55] = 0xffff;
        for (int i = 2; i < FW+128; ++i) frame[1] -= frame[i];
        interval(missed);
        int n = gk_hx_decode(&a, frame, sizeof(frame), w->contact);
        assert(n == (missed == 1) && gk_hx_held_only(&a) == (n == 1));
        assert(!a.fw_finger && !a.contact_count && a.touch_active == (n == 1));
        if (n) {
            assert(a.tracks[0].active && a.tracks[0].missed == 1);
            const struct GkContact *p = w->contact;
            assert(p->x == last.x && p->y == last.y && p->id == last.id && !p->palm);
        }
#ifdef HX_ADJUST_HID
        x = adjust_submit(n ? w->contact : NULL);
        assert(x == last.x);
#endif
    }
    assert(a.stats.tracks_lost == 1 && !a.tracks[0].active && gk_hx_frame_quiet(&a));
    return x;
}

static void raw_adjust(int sign, int px, int width, int back)
{
    struct wire w = {.hz = 120};
    gk_hx_begin(&a);
    assert(!scan(&w, 0, false, false));
    for (int i = 0; i < 3; ++i) decode_adjust(&w, 0, 10, !!i);
    for (int i = 0; i < 12; ++i) decode_adjust(&w, 0, -14, 1);
    assert(!a.tracks[0].anchored);
    struct point out = {0, 0};
    for (int y = -13; y <= -2; ++y)
        out = decode_adjust(&w, y > -2-width ? sign*px : 0, y, 1);
    int pre = sign*out.x;
    if (back == POST)
        printf("raw,120,%d,2,%d,%d,%d,%d", sign < 0, px, width, pre, out.y+2);
    for (int t = 1; t <= back; ++t) {
        out = decode_adjust(&w, 0, t-2, 1);
        if (back == POST) printf(",%d,%d,%d", t, sign*out.x, out.y-(t-2));
    }
    int up = sign*(1279-release_adjust(&w));
    assert(up == sign*out.x);
    if (back == POST) putchar('\n');
    else printf("release,%d,%d,%d,%d,%d,%d\n", sign, px, width, back, pre, up);
}

int main(void)
{
    assert(gk_hx_state_size() == sizeof(a));
    for (int sign = -1; sign <= 1; sign += 2)
        for (int px = 1; px <= 3; ++px)
            for (int width = 1; width <= 6; ++width) {
                raw_adjust(sign, px, width, POST);
#ifdef HX_ADJUST_HID
                for (int back = 1; back <= 6; ++back)
                    raw_adjust(sign, px, width, back);
#endif
            }
    for (int hz = 0; hz <= 120; hz += 60) {
        for (int o = 0; o < 8; ++o) {
            for (int speed = 1; speed <= 16; ++speed) {
                for (int px = 1; px <= 3; ++px) {
                    measure("step", hz, o, speed, px, 0);
                    for (int width = 1; width <= 6; ++width)
                        measure("return", hz, o, speed, px, width);
                }
                measure("stop", hz, o, speed, 0, 0);
                for (int after = 1; after <= 16; ++after) {
                    measure("reverse", hz, o, speed, after, 0);
                    measure("corner", hz, o, speed, after, 0);
                }
            }
        }
    }
    return 0;
}
