// SPDX-License-Identifier: GPL-2.0-only
// Sensor fixture for himax_tablet.py. Use only the public frame adapter.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "HimaxFrame.h"

enum { ROWS = 40, COLS = 60, FW = 2 + ROWS * COLS, WORDS = 5132 / 2 };

static unsigned noise(unsigned *s)
{
    *s ^= *s << 13;
    *s ^= *s >> 17;
    *s ^= *s << 5;
    return *s;
}

static void sensor(uint16_t *frame, int finger, double x, double y, unsigned seed)
{
    // Invert the landscape mapping. Cell centres are at half pitches.
    const double cx = (2559.5 - x) * COLS / 2560.;
    const double cy = (1599.5 - y) * ROWS / 1600.;
    int common = seed ? (int)(noise(&seed) % 33) - 16 : 0;
    int peak = seed ? 4100 + (int)(noise(&seed) % 401) : 4300;
    frame[0] = 0xa55a;
    frame[FW + 54] = finger ? 0 : 255;
    frame[FW + 55] = 255;
    for (int r = 0; r < ROWS; r++) {
        for (int c = 0; c < COLS; c++) {
            int raw = 0x7ffe + common;
            if (seed)
                raw += (int)(noise(&seed) % 49) - 24;
            // Elliptical pressure footprint, naturally truncated by the bezel.
            if (finger && (r || c)) {
                double dx = (c + .5 - cx) / .78, dy = (r + .5 - cy) / .83;
                double d2 = dx * dx + dy * dy;
                if (d2 < 25.)
                    raw += (int)(peak * exp(-.5 * d2) + .5);
            }
            frame[2 + r * COLS + c] = (uint16_t)raw;
        }
    }
    unsigned sum = 0;
    for (int i = 2; i < FW + 128; i++)
        sum += frame[i];
    frame[1] = (uint16_t)(0u - sum);
}

int main(void)
{
    uint16_t frame[WORDS] = {0};
    void *state = malloc(gk_hx_state_size());
    if (!state)
        return 1;
    unsigned dt, seed, i = 0;
    uint64_t now = 0, last = 0;
    int finger, fields;
    double x, y;
    while ((fields = scanf("%u%d%lf%lf%u", &dt, &finger, &x, &y, &seed)) == 5) {
        if (!dt) {
            gk_hx_begin(state);
            last = 0;
        } else if (!i)
            return 2;
        now += dt;
        sensor(frame, finger, x, y, seed);
        struct GkContact p[10] = {0};
        // GaokunSpi advances its clock only on fresh contact reports.
        unsigned hz = gk_hx_set_interval(state, last ? (now - last) * 1000 : 0);
        int n = gk_hx_decode(state, frame, sizeof(frame), p);
        if (n < 0) {
            fprintf(stderr, "adapter rejected frame %u, code %d\n", i, n);
            return 3;
        }
        bool held = n && gk_hx_held_only(state);
        if (!held)
            last = n ? now : 0;
        printf("%d %d %d %d %d %d %d %u\n", n, p[0].id, p[0].palm, p[0].x, p[0].y,
               gk_hx_frame_quiet(state), held, hz);
        i++;
    }
    free(state);
    return fields == EOF && !ferror(stdin) && i ? 0 : 4;
}
