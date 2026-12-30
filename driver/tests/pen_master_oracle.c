// SPDX-License-Identifier: GPL-2.0-only
// Host-only differential reference at the exact input/0029 observation point.
#include "HimaxFrame.h"
#include "hx-algo.h"

static struct hx_algo observed, baseline, pre;
static struct GkContact expected[10];

void *begin(void) {
    gk_hx_begin(&observed);
    gk_hx_begin(&baseline);
    gk_hx_begin(&pre);
    return &observed;
}

void threshold(int16_t value) {
    observed.macro_threshold = baseline.macro_threshold = pre.macro_threshold = value;
}

int reference(const uint16_t *wire, size_t size) {
    const int rc = gk_hx_decode(&baseline, wire, size, expected);
    if (rc >= 0) {
        pre.fw_finger = baseline.fw_finger;
        hx_preprocess_frame(&pre, wire + 2);
    }
    return rc;
}

bool unchanged(int rc, const struct GkContact *actual) {
    // Compare defined outputs and scalar arrays, excluding C struct padding.
    if (memcmp(observed.frame, baseline.frame, sizeof observed.frame) ||
        memcmp(observed.base_q8, baseline.base_q8, sizeof observed.base_q8) ||
        observed.stats.frames != baseline.stats.frames ||
        observed.touch_active != baseline.touch_active ||
        gk_hx_starting(&observed) != gk_hx_starting(&baseline)) return false;
    for (int i = 0; i < rc; ++i)
        if (expected[i].x != actual[i].x || expected[i].y != actual[i].y ||
            expected[i].id != actual[i].id || expected[i].palm != actual[i].palm ||
            expected[i].held != actual[i].held)
            return false;
    return true;
}

bool touched(unsigned r, unsigned c) {
    return pre.frame[r][c] >= pre.macro_threshold;
}
