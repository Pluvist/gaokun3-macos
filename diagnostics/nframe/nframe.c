// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "nframe.h"

#include <float.h>
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Inclusive API limits apply to the period before the two absolute times
// are rounded to double. Use the uncertainty towards the nearest boundary
// only on the exceptional path. Do not extend either boundary by more than 1 us.
static bool period_in_range(double timestamp, double target, double period)
{
    if (period >= 0.001 && period <= 1.0) return true;
    if (period < 0.001 - 1e-6 || period > 1.0 + 1e-6) return false;
    if (period < 0.001) {
        const double slack = 0.5 * ((nextafter(target, INFINITY) - target) +
                                    (timestamp - nextafter(timestamp, -INFINITY)));
        return 0.001 - period <= slack;
    }
    const double slack = 0.5 * ((target - nextafter(target, -INFINITY)) +
                                (nextafter(timestamp, INFINITY) - timestamp));
    // Equality would require both midpoint ties to round outwards.
    // Adding one second preserves tie parity on the same binary grid.
    return period - 1.0 < slack;
}

void nf_observe(NFStats *s, double arrival, double timestamp, double target)
{
    ++s->callbacks;
    const double elapsed = arrival - s->arrival;
    if (!isfinite(arrival) || elapsed <= 0 || (s->arrival > 0 && elapsed > NF_MAX_SECONDS)) {
        ++s->invalid_arrivals;
        s->adjacent = false;  // Never bridge across an invalid sample.
        s->have_timing = false;
        return;
    }

    const double period = target - timestamp;
    const double advance = target - s->target;
    // Check against the last valid pair even during a run of frozen clocks.
    // have_timing separately tracks adjacency for classification.
    const bool valid = isfinite(timestamp) && timestamp > s->timestamp && isfinite(target)
        && period_in_range(timestamp, target, period)
        && advance > 0 && (s->target == 0 || advance <= NF_MAX_SECONDS + 1);
    if (!valid) ++s->invalid_timing;

    if (s->adjacent) {
        if (s->count >= s->capacity) {
            ++s->overflow;
        } else {
            s->intervals_ms[s->count++] = elapsed * 1000.0;
            if (valid && s->have_timing) {
                const double budget = fmax(period, s->period);
                // Each difference of rounded host timestamps can be off by
                // one ulp. The error of comparing a delta with k periods
                // grows as (1 + k) ulps, not as a fixed fraction of a period.
                const double uncertainty = DBL_EPSILON * target;
                const double slack = DBL_EPSILON * arrival + 1.5 * uncertainty;
                if (fabs(period - s->period) > 0.05 * budget + 2 * uncertainty) {
                    ++s->period_changes;
                } else if (2 * uncertainty < 0.05 * budget && slack < 0.25 * budget) {
                    // Compare only when roundoff is below the 5% change
                    // threshold and the arrival slack is under a quarter slot.
                    ++s->comparable;
                    if (elapsed + slack >= 1.5 * budget) ++s->long_intervals;
                    const double ratio = advance / budget;
                    const double tolerance = fmin(0.25, (1 + ratio) * uncertainty / budget);
                    const double slots = floor(ratio + 0.5 + tolerance);
                    if (slots >= 2) {
                        ++s->target_gaps;
                        s->missed_estimate += (uint64_t)slots - 1;
                    }
                }
            }
        }
    }
    s->arrival = arrival;
    s->adjacent = true;
    s->have_timing = valid;
    if (valid) {
        s->timestamp = timestamp;
        s->target = target;
        s->period = period;
    }
}

static int by_time(const void *a, const void *b)
{
    const double x = *(const double *)a, y = *(const double *)b;
    return (x > y) - (x < y);
}

bool nf_summary(NFStats *s, NFMilliseconds *out)
{
    const size_t n = s->count;
    if (!n) return false;
    double *v = s->intervals_ms;
    qsort(v, n, sizeof(*v), by_time);
    // Nearest rank, ceil(p*n/100)-1, expressed without rounding to float.
    *out = (NFMilliseconds){ v[n - 1 - n / 2], v[n - 1 - n / 20],
                             v[n - 1 - n / 100], v[n - 1] };
    return true;
}

int nf_seconds(int argc, const char *const argv[])
{
    if (argc == 1) return 30;
    if (argc != 3 || strcmp(argv[1], "--seconds") != 0) return 0;
    const char *digits = argv[2];
    const size_t length = strlen(digits);
    if (length == 0 || length > 3 || strspn(digits, "0123456789") != length) return 0;
    const int seconds = atoi(digits);
    return seconds <= NF_MAX_SECONDS ? seconds : 0;
}

bool nf_format_report(char out[NF_REPORT_SIZE], NFStats *s, int seconds, double elapsed)
{
    NFMilliseconds ms;
    char times[128] = "p50_ms=NA p95_ms=NA p99_ms=NA max_ms=NA";
    char gaps[128] = "long_intervals=NA target_gaps=NA missed_estimate=NA";
    if (nf_summary(s, &ms))
        snprintf(times, sizeof(times), "p50_ms=%.3f p95_ms=%.3f p99_ms=%.3f max_ms=%.3f",
                 ms.p50, ms.p95, ms.p99, ms.max);
    if (s->comparable)
        snprintf(gaps, sizeof(gaps), "long_intervals=%zu target_gaps=%zu missed_estimate=%" PRIu64,
                 s->long_intervals, s->target_gaps, s->missed_estimate);
    const int n = snprintf(out, NF_REPORT_SIZE,
        "nframe=1 source=display_link_arrival screen=primary requested_s=%d elapsed_s=%.3f\n"
        "callbacks=%zu intervals=%zu invalid_arrivals=%zu invalid_timing=%zu overflow=%zu\n"
        "%s\ncomparable=%zu period_changes=%zu unclassified=%zu %s\n",
        seconds, elapsed, s->callbacks, s->count, s->invalid_arrivals, s->invalid_timing,
        s->overflow, times, s->comparable, s->period_changes,
        s->count - s->comparable - s->period_changes, gaps);
    return n > 0 && n < NF_REPORT_SIZE;
}

// Consume the complete, fixed schema exported by gaokun_cadence_read.
// Refuse a truncated or newer schema instead of printing raw sysctl data.
static bool field(const char **pos, const char *prefix, uint64_t max, uint64_t *out)
{
    const size_t n = strlen(prefix);
    if (strncmp(*pos, prefix, n)) return false;
    const char *p = *pos + n;
    if (*p < '0' || *p > '9' || (*p == '0' && p[1] >= '0' && p[1] <= '9')) return false;
    uint64_t v = 0;
    do {
        const unsigned digit = (unsigned)(*p++ - '0');
        if (v > (max - digit) / 10) return false;
        v = v * 10 + digit;
    } while (*p >= '0' && *p <= '9');
    *out = v;
    *pos = p;
    return true;
}

bool nf_panel_decode(NFPanel *out, const char *data, size_t length)
{
    *out = (NFPanel){0};
    if (!data || !length || length > NF_PANEL_SIZE || data[length - 1] ||
        memchr(data, 0, length - 1)) return false;
    const char *p = data;
    NFPanel panel = {0};
    uint64_t x;
    static const char *const names[] = {
        "hz=", " seen=", " gaps=", " late=", " bins=", "/", "/", "/", "/", "/", "/",
        " ok=", " go=", " off=", " order=", " access=", " stale=", " pause=", " hit=",
        " other=", " miss=", " waitUs=", " gap=", " alloc=", " aged=", " unknown="
    };
    uint32_t *const values[] = {
        &panel.hz, &panel.seen, &panel.gaps, &panel.late, &panel.bins[0], &panel.bins[1],
        &panel.bins[2], &panel.bins[3], &panel.bins[4], &panel.bins[5], &panel.bins[6]
    };
    for (size_t i = 0; i < sizeof(names) / sizeof(names[0]); ++i) {
        const bool wide = !strcmp(names[i], " waitUs=");
        if (!field(&p, names[i], wide ? UINT64_MAX : UINT32_MAX, &x)) return false;
        if (i < sizeof(values) / sizeof(values[0])) *values[i] = (uint32_t)x;
        if (wide) panel.guard_us = x;
    }
    uint64_t total = panel.gaps;
    for (size_t i = 0; i < 7; ++i) total += panel.bins[i];
    if (*p || (panel.hz != 60 && panel.hz != 120) || total != panel.seen ||
        panel.late > panel.seen) return false;
    *out = panel;
    return true;
}

bool nf_panel_report(char out[NF_PANEL_SIZE], const NFPanel *pre, const NFPanel *post)
{
    strcpy(out, "panel=unknown\n");
    if (!pre->hz || pre->hz != post->hz || post->seen < pre->seen ||
        post->gaps < pre->gaps || post->late < pre->late || post->guard_us < pre->guard_us)
        return false;
    uint32_t bins[7];
    const uint32_t seen = post->seen - pre->seen;
    const uint32_t late = post->late - pre->late;
    const uint32_t gaps = post->gaps - pre->gaps;
    uint64_t total = gaps;
    for (size_t i = 0; i < 7; ++i) {
        if (post->bins[i] < pre->bins[i]) return false;
        bins[i] = post->bins[i] - pre->bins[i];
        total += bins[i];
    }
    if (total != seen || late > seen) return false;
    // The seventh bin remains open ended. Late confirmations overlap bins.
    // These are absolute counts between the two reads, not application FPS.
    const int n = snprintf(out, NF_PANEL_SIZE,
        "panel=gaokun_cadence endpoint_hz=%u seen=%u gaps=%u late=%u "
        "vblanks_1_to_6_then_7plus=%u/%u/%u/%u/%u/%u/%u guard_wait_us=%" PRIu64 "\n",
        pre->hz, seen, gaps, late, bins[0], bins[1], bins[2], bins[3], bins[4], bins[5],
        bins[6], post->guard_us - pre->guard_us);
    return n > 0 && n < NF_PANEL_SIZE;
}
