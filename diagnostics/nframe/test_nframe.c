// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "nframe.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(condition) do { if (!(condition)) { \
    fprintf(stderr, "FAIL at line %d: %s\n", __LINE__, #condition); exit(1); \
} } while (0)
#define CLOSE(value, expected) CHECK(fabs((value) - (expected)) < 0.00001)
#define INIT(buffer) { .intervals_ms = (buffer), .capacity = sizeof(buffer) / sizeof(double) }

static const double base = 1000000.0;

static void sample(NFStats *s, double arrival, double target, double hz)
{
    nf_observe(s, base + arrival, base + target - 1.0 / hz, base + target);
}

static void steady(int hz)
{
    double data[1200];
    NFStats s = INIT(data);
    NFMilliseconds ms;
    for (int i = 0; i <= 10 * hz; ++i)
        sample(&s, (double)i / hz, (double)(i + 1) / hz, hz);
    CHECK(s.callbacks == (size_t)(10 * hz + 1) && s.count == s.callbacks - 1);
    CHECK(s.comparable == s.count && !s.period_changes && !s.overflow);
    CHECK(!s.invalid_arrivals && !s.invalid_timing && !s.long_intervals);
    CHECK(!s.target_gaps && !s.missed_estimate);
    CHECK(nf_summary(&s, &ms));
    CLOSE(ms.p50, 1000.0 / hz);
    CLOSE(ms.p95, 1000.0 / hz);
    CLOSE(ms.p99, 1000.0 / hz);
    CLOSE(ms.max, 1000.0 / hz);
    printf("PASS simulated %d Hz intervals=%zu p99_ms=%.3f\n", hz, s.count, ms.p99);
}

static void switched(void)
{
    double data[5];
    NFStats s = INIT(data);
    NFMilliseconds ms;
    // Deliberate target gaps at transitions in both directions.
    const int ticks[] = {0, 2, 8, 9, 16, 18};
    const int hz[] = {60, 60, 120, 120, 60, 60};
    for (int i = 0; i < 6; ++i)
        sample(&s, ticks[i] / 120.0, (ticks[i] + 1) / 120.0, hz[i]);
    CHECK(s.period_changes == 2 && s.comparable == 3 && s.count == 5);
    CHECK(!s.long_intervals && !s.target_gaps && !s.missed_estimate);
    CHECK(nf_summary(&s, &ms));
    CLOSE(ms.max, 7000.0 / 120);
    puts("PASS 60 -> 120 -> 60 Hz, transition intervals retained but unclassified");
}

static void restart_and_second_boundaries(void)
{
    // Real capture() zero-initializes NFStats once per process. A new clock
    // origin must not be spliced onto the prior process's final callback.
    double data[5];
    NFStats first = INIT(data);
    char text[NF_REPORT_SIZE];
    sample(&first, 100.0, 100.0 + 1.0 / 60, 60);
    sample(&first, 101.0, 101.0 + 1.0 / 60, 60);
    CHECK(first.count == 1 && first.long_intervals == 1 &&
          first.target_gaps == 1 && first.missed_estimate == 59);

    NFStats next = INIT(data);
    // Integer 1/120 s ticks. Steady pairs cross or land on whole seconds.
    // The 125-tick pause is a period change, not a comparable missed slot.
    const int arrivals[] = {119, 121, 246, 247, 359, 360};
    const int periods[] = {2, 2, 1, 1, 1, 1};
    for (size_t i = 0; i < sizeof(arrivals) / sizeof(arrivals[0]); ++i) {
        const double now = (double)arrivals[i] / 120.0;
        nf_observe(&next, now, now, (double)(arrivals[i] + periods[i]) / 120.0);
    }
    CHECK(next.callbacks == 6 && next.count == 5 && next.comparable == 4);
    CHECK(next.period_changes == 1 && !next.invalid_arrivals && !next.invalid_timing);
    CHECK(!next.overflow && next.long_intervals == 1 && next.target_gaps == 1);
    CHECK(next.missed_estimate == 111);  // Only the 112-tick same-period gap.
    CHECK(nf_format_report(text, &next, 3, 3.0));
    CHECK(strstr(text, "p50_ms=16.667 p95_ms=1041.667 p99_ms=1041.667 max_ms=1041.667"));
    CHECK(strstr(text, "comparable=4 period_changes=1 unclassified=0 "
                       "long_intervals=1 target_gaps=1 missed_estimate=111"));

    // Dropped observations, a refresh switch and a confirmed zero delta are
    // distinct. Neither a callback gap nor a zero delta reports panel color.
    const NFPanel old = {.hz=60, .seen=500, .gaps=1, .bins={499}, .guard_us=800};
    const NFPanel fresh = {.hz=60, .seen=3, .gaps=1, .bins={2}, .guard_us=2};
    const NFPanel fast = {.hz=120, .seen=4, .gaps=1, .bins={3}, .guard_us=4};
    const NFPanel later = {.hz=120, .seen=5, .gaps=1, .late=1, .bins={3,0,0,0,0,0,1},
                           .guard_us=5};
    char panel[NF_PANEL_SIZE];
    CHECK(!nf_panel_report(panel, &old, &fresh) && !strcmp(panel, "panel=unknown\n"));
    CHECK(!nf_panel_report(panel, &fresh, &fast) && !strcmp(panel, "panel=unknown\n"));
    CHECK(nf_panel_report(panel, &fast, &fast) && strstr(panel, "endpoint_hz=120 seen=0 gaps=0"));
    CHECK(nf_panel_report(panel, &fast, &later));
    CHECK(!strcmp(panel, "panel=gaokun_cadence endpoint_hz=120 seen=1 gaps=0 late=1 "
                         "vblanks_1_to_6_then_7plus=0/0/0/0/0/0/1 guard_wait_us=1\n"));
    puts("PASS fresh capture, whole seconds, refresh transition, real gap and independent panel deltas");
}

static void stalled(void)
{
    double data[4];
    NFStats s = INIT(data);
    const int ticks[] = {0, 1, 4, 5, 10};
    for (int i = 0; i < 5; ++i)
        sample(&s, ticks[i] / 60.0, (ticks[i] + 1) / 60.0, 60);
    CHECK(s.comparable == 4 && s.long_intervals == 2);
    CHECK(s.target_gaps == 2 && s.missed_estimate == 6);
    NFMilliseconds ms;
    CHECK(nf_summary(&s, &ms));
    CLOSE(ms.max, 5000.0 / 60);
    puts("PASS stalls of 3 and 5 periods, 2 long intervals, 6 estimated missing slots");
}

static void jitter(void)
{
    double data[100];
    NFStats s = INIT(data);
    NFMilliseconds ms;
    for (int i = 0; i <= 100; ++i) {
        const double delay = (i % 2) ? 0.005 : 0;
        sample(&s, i / 120.0 + delay, (i + 1) / 120.0, 120);
    }
    CHECK(s.long_intervals == 50 && s.comparable == 100);
    CHECK(!s.target_gaps && !s.missed_estimate);
    CHECK(nf_summary(&s, &ms));
    CLOSE(ms.p50, 1000.0 / 120 - 5);
    CLOSE(ms.p95, 1000.0 / 120 + 5);
    CLOSE(ms.p99, ms.p95);
    puts("PASS alternating 5 ms arrival jitter at 120 Hz, no estimated loss");
}

static void ranks(void)
{
    double data[100];
    NFStats s = INIT(data);
    NFMilliseconds ms;
    double t = 0;
    sample(&s, t, t + 0.01, 100);
    for (int i = 100; i; --i) {
        t += i / 1000.0;
        sample(&s, t, t + 0.01, 100);
    }
    CHECK(nf_summary(&s, &ms));
    CLOSE(ms.p50, 50);
    CLOSE(ms.p95, 95);
    CLOSE(ms.p99, 99);
    CLOSE(ms.max, 100);
    puts("PASS nearest ranks on descending 100..1 ms intervals");
}

static void invalid_inputs(void)
{
    double data[8];
    NFStats s = INIT(data);
    NFMilliseconds ms;
    CHECK(!nf_summary(&s, &ms));
    sample(&s, 0, 0.01, 100);
    CHECK(!nf_summary(&s, &ms));
    sample(&s, 0, 0.02, 100);
    sample(&s, -0.01, 0.03, 100);
    sample(&s, NAN, 0.04, 100);
    sample(&s, INFINITY, 0.05, 100);
    sample(&s, 0.05, 0.06, 100);
    CHECK(s.invalid_arrivals == 4 && s.count == 0);
    nf_observe(&s, base + 0.06, NAN, base + 0.07);
    nf_observe(&s, base + 0.07, base, INFINITY);
    nf_observe(&s, base + 0.08, base, base);
    nf_observe(&s, base + 0.09, base, base - 1);
    sample(&s, 0.10, 0.11, 100);
    sample(&s, 0.11, 0.11, 100);  // repeated target
    sample(&s, 0.12, 0.13, 100);
    sample(&s, 0.13, 0.14, 100);
    CHECK(s.invalid_timing == 5 && s.count == 8 && s.comparable == 1);
    CHECK(!s.missed_estimate && !s.long_intervals && !s.overflow);
    CHECK(nf_summary(&s, &ms));
    CLOSE(ms.p50, 10);
    CLOSE(ms.max, 10);
    puts("PASS invalid clocks, repeated targets, missing metadata, no bridged intervals");
}

static void timing_limits(void)
{
    // Rounding the two endpoints independently puts both differences out of range.
    const struct { double stamp, target; bool valid; } cases[] = {
        {1, 1.001, true}, {63.001, 64.001, true},
        {1, nextafter(1.001, -INFINITY), false},
        {63.001, nextafter(64.001, INFINITY), false},
        {2, nextafter(3, INFINITY), false}
    };
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        NFStats s = {0};
        nf_observe(&s, 1, cases[i].stamp, cases[i].target);
        CHECK(s.have_timing == cases[i].valid && s.invalid_timing == !cases[i].valid);
    }

    // The period changes by exactly 5%, then by just over 5%.
    double data[3];
    NFStats s = INIT(data);
    const double u = 0x1p-10;
    nf_observe(&s, 1, 1, 1 + 20 * u);
    nf_observe(&s, 1 + u, 1 + 100 * u, 1 + 119 * u);
    nf_observe(&s, 1 + 2 * u, 1 + 200 * u, 1 + 220 * u + 0x1p-32);
    nf_observe(&s, 1 + 3 * u, 1 + 201 * u, 1 + 220 * u + 0x1p-32);
    CHECK(s.count == 3 && s.comparable == 1 && s.period_changes == 1);
    CHECK(s.invalid_timing == 1 && s.target_gaps == 1 && s.missed_estimate == 4);

    // Only two ulps per period. Do not report a steady pair as a stall.
    const double t = 0x1p44, p = 0x1p-7;
    NFStats coarse = INIT(data);
    nf_observe(&coarse, t, t, t + p);
    nf_observe(&coarse, t + p, t + p, t + 2 * p);
    CHECK(coarse.count == 1 && !coarse.comparable && !coarse.period_changes);
    CHECK(!coarse.invalid_timing && !coarse.long_intervals && !coarse.target_gaps);
    puts("PASS inclusive timing limits, near misses, 5% switch, repeat and coarse clocks");
}

static void bounds(void)
{
    double data[] = {0, 12345};
    NFStats s = { .intervals_ms = data, .capacity = 1 };
    NFMilliseconds ms;
    sample(&s, 0, 0.01, 100);
    sample(&s, 0.015, 0.025, 100);
    sample(&s, 0.045, 0.055, 100);
    CHECK(s.count == 1 && s.overflow == 1 && data[1] == 12345);
    CHECK(s.long_intervals == 1 && s.missed_estimate == 1);
    CHECK(nf_summary(&s, &ms));
    CLOSE(ms.p50, 15);
    CLOSE(ms.p99, 15);
    NFStats zero = {0};
    sample(&zero, 0, 0.01, 100);
    sample(&zero, 0.01, 0.02, 100);
    sample(&zero, 700, 700.01, 100);
    CHECK(zero.overflow == 1 && zero.invalid_arrivals == 1 && !nf_summary(&zero, &ms));
    puts("PASS 1.5-period boundary, singleton, overflow, zero capacity, discontinuity");
}

// Build each absolute timestamp independently. Check both sides of the
// boundary, including a 1 ns offset at small host times and long uptimes.
static void half_periods(void)
{
    const double epochs[] = {10, 1e6, 0x1p26, 1e8, 1e9, 0x1p30};
    const int rates[] = {60, 120, 240};
    unsigned cases = 0, long_errors = 0, gap_errors = 0;
    for (size_t i = 0; i < sizeof(epochs) / sizeof(*epochs); ++i) {
        for (size_t j = 0; j < sizeof(rates) / sizeof(*rates); ++j) {
            const double p = 1.0 / rates[j];
            for (int phase = 0; phase < 16; ++phase) {
                const double start = epochs[i] + phase / 1000.0;
                for (int side = -1; side <= 1; ++side) {
                    const double delta = 1.5 * p + side * (i < 2 ? 1e-9 : 2e-6);
                    double data[1];
                    NFStats s = INIT(data);
                    nf_observe(&s, start, start, start + p);
                    nf_observe(&s, start + delta, start + delta, start + (delta + p));
                    CHECK(s.comparable == 1 && s.count == 1);
                    const unsigned expected = side >= 0 ? 1u : 0u;
                    if (s.long_intervals != expected) ++long_errors;
                    if (s.missed_estimate != expected || s.target_gaps != expected) ++gap_errors;
                    ++cases;
                }
            }
        }
    }
    printf("half-period cases=%u long_errors=%u gap_errors=%u\n",
           cases, long_errors, gap_errors);
    CHECK(!long_errors && !gap_errors);
}

static void frozen(void)
{
    double data[9];
    NFStats s = INIT(data);
    nf_observe(&s, 1, 1, 1.01);
    for (int i = 1; i <= 3; ++i)
        nf_observe(&s, 1 + i * 0.01, 1, 1.01);
    nf_observe(&s, 1.04, 1, 1.05);          // frozen timestamp, target moves
    nf_observe(&s, 1.05, 0.99, 1.06);       // timestamp rollback
    nf_observe(&s, 1.06, 1.001, 1.005);     // target rollback
    nf_observe(&s, 1.07, 1.07, 1.08);
    nf_observe(&s, 1.08, 1.08, 1.09);
    CHECK(s.count == 8 && s.invalid_timing == 6 && s.comparable == 1);
    CHECK(!s.period_changes && !s.target_gaps && !s.missed_estimate);
    nf_observe(&s, 900, 900, 900.01);       // out-of-window spike
    nf_observe(&s, 1.09, 1.09, 1.10);
    CHECK(s.count == 8 && s.invalid_arrivals == 1);
    nf_observe(&s, 1.10, 1.10, 1.11);
    CHECK(s.count == 9 && s.comparable == 2);
    CLOSE(data[8], 10.0);
    puts("PASS frozen clocks, rollbacks and recovery after a clock spike");
}

static unsigned random_step(unsigned *state)
{
    *state = (unsigned)((48271ULL * *state) % 2147483647ULL);
    return *state;
}

static unsigned hist_rank(const unsigned *hist, unsigned n, unsigned percentile)
{
    const unsigned rank = (n * percentile + 99) / 100;
    unsigned total = 0;
    for (unsigned bin = 1; bin <= 100; ++bin) {
        total += hist[bin];
        if (total >= rank) return bin;
    }
    return 0;
}

static void percentile_properties(void)
{
    unsigned seed = 731;
    for (unsigned n = 1; n <= 257; ++n) {
        double data[257];
        NFStats s = INIT(data);
        unsigned hist[101] = {0};
        unsigned t = 1000;
        for (unsigned i = 0; i <= n; ++i) {
            if (i) {
                const unsigned delta = random_step(&seed) % 100 + 1;
                ++hist[delta];
                t += delta;
            }
            nf_observe(&s, t / 1000.0, t / 1000.0, (t + 10) / 1000.0);
        }
        NFMilliseconds ms;
        CHECK(nf_summary(&s, &ms) && s.count == n);
        CLOSE(ms.p50, hist_rank(hist, n, 50));
        CLOSE(ms.p95, hist_rank(hist, n, 95));
        CLOSE(ms.p99, hist_rank(hist, n, 99));
        CLOSE(ms.max, hist_rank(hist, n, 100));
    }
    puts("PASS independent millisecond histogram ranks, lengths 1..257, seed=731");
}

static void mixed_properties(void)
{
    enum { steps = 10000 };
    double data[steps];
    NFStats s = INIT(data);
    unsigned seed = 7919, ticks = 0, prev_period = 0;
    unsigned n = 0, comparable = 0, changes = 0, stalls = 0, missed = 0;
    unsigned invalid_arrivals = 0, invalid_timing = 0;
    bool prev_arrival = false, prev_timing = false;
    for (int i = 0; i < steps; ++i) {
        // Oracle uses integer 1/120-second ticks, never measured floating deltas.
        const unsigned period = 1 + random_step(&seed) % 2;
        const unsigned slots = 1 + random_step(&seed) % 5;
        const unsigned dt = period == prev_period ? period * slots : 3;
        ticks += dt;
        const double now = 1e8 + ticks / 120.0;
        const unsigned fault = random_step(&seed) % 16;
        const bool arrival_ok = fault > 1;
        const bool timing_ok = fault > 3;
        const double bad = (fault % 2) ? NAN : -INFINITY;
        nf_observe(&s, arrival_ok ? now : bad, timing_ok ? now : bad,
                   1e8 + (ticks + period) / 120.0);
        if (!arrival_ok) ++invalid_arrivals;
        else if (!timing_ok) ++invalid_timing;
        if (arrival_ok && prev_arrival) {
            CHECK(s.count == n + 1);
            CHECK(fabs(data[n] - dt * 1000.0 / 120) < 0.00002);
            ++n;
            if (timing_ok && prev_timing) {
                if (period != prev_period) ++changes;
                else {
                    ++comparable;
                    if (slots > 1) ++stalls;
                    missed += slots - 1;
                }
            }
        }
        CHECK(s.count == n && s.comparable == comparable && s.period_changes == changes);
        CHECK(s.long_intervals == stalls && s.target_gaps == stalls);
        CHECK(s.missed_estimate == missed && s.invalid_arrivals == invalid_arrivals);
        CHECK(s.invalid_timing == invalid_timing && !s.overflow);
        prev_arrival = arrival_ok;
        prev_timing = timing_ok;
        prev_period = period;
    }
    printf("PASS mixed seed=7919 callbacks=%zu intervals=%u changes=%u comparable=%u\n",
           s.callbacks, n, changes, comparable);
}

static void arguments_and_report(void)
{
    const char *args[] = {"nframe", "--seconds", "1", "extra"};
    CHECK(nf_seconds(1, args) == 30 && !nf_seconds(2, args) && !nf_seconds(4, args));
    for (int i = 0; i < 1000; ++i) {
        char digits[4];
        snprintf(digits, sizeof(digits), "%d", i);
        args[2] = digits;
        CHECK(nf_seconds(3, args) == (i >= 1 && i <= 600 ? i : 0));
    }
    const char *invalid[] = {"", "-1", "+1", " 1", "1 ", "1.0", "1s", "0001", "4294967297"};
    for (size_t i = 0; i < sizeof(invalid) / sizeof(*invalid); ++i) {
        args[2] = invalid[i];
        CHECK(!nf_seconds(3, args));
    }
    args[1] = "--other";
    args[2] = "10";
    CHECK(!nf_seconds(3, args));
    char out[NF_REPORT_SIZE];
    double data[1];
    NFStats s = INIT(data);
    CHECK(nf_format_report(out, &s, 600, 600.125));
    CHECK(strcmp(out,
        "nframe=1 source=display_link_arrival screen=primary requested_s=600 elapsed_s=600.125\n"
        "callbacks=0 intervals=0 invalid_arrivals=0 invalid_timing=0 overflow=0\n"
        "p50_ms=NA p95_ms=NA p99_ms=NA max_ms=NA\n"
        "comparable=0 period_changes=0 unclassified=0 long_intervals=NA target_gaps=NA missed_estimate=NA\n"
        ) == 0);
    sample(&s, 0, 0.01, 100);
    sample(&s, 0.025, 0.035, 100);
    CHECK(nf_format_report(out, &s, 1, 1.002));
    CHECK(strstr(out, "requested_s=1 elapsed_s=1.002\n"));
    CHECK(strstr(out, "p50_ms=25.000 p95_ms=25.000 p99_ms=25.000 max_ms=25.000\n"));
    CHECK(strstr(out, "long_intervals=1 target_gaps=1 missed_estimate=2\n"));
    puts("PASS duration limits, zero-callback NA, requested/elapsed seconds and millisecond report");
}

static void panel_snapshots(void)
{
    // Same field order and terminal NUL as gaokun_cadence_read on #9 and M9.
#define NF_CORE " ok=0 go=1 off=2 order=3 access=4 stale=5 pause=6 hit=7 other=8 miss=9 waitUs="
#define NF_END " gap=1 alloc=2 aged=3 unknown=4"
#define NF_HEAD "hz=60 seen=21 gaps=1 late=1 bins=12/2/2/1/1/1/1"
    const char a[] = NF_HEAD NF_CORE "18446744073709551603" NF_END;
    const char b[] = "hz=60 seen=25 gaps=2 late=2 bins=13/3/2/1/1/1/2"
                     NF_CORE "18446744073709551615" NF_END;
    const char *bad[] = {
        NF_HEAD NF_CORE "18446744073709551616" NF_END, NF_HEAD NF_CORE "-1" NF_END,
        NF_HEAD NF_CORE "01" NF_END, NF_HEAD NF_CORE "1" NF_END " seen=25",
        NF_HEAD NF_CORE "1" NF_END " private", NF_HEAD NF_CORE "" NF_END,
        "hz=60 seen=4294967296 gaps=1 late=0 bins=4294967295/0/0/0/0/0/0" NF_CORE "0" NF_END,
        "hz=120 seen=3 gaps=1 late=4 bins=2/0/0/0/0/0/0" NF_CORE "0" NF_END,
        "hz=60 seen=2 gaps=0 late=1 bins=1/0/0/0/0/0/0" NF_CORE "0" NF_END,
        "hz=0 seen=0 gaps=0 late=0 bins=0/0/0/0/0/0/0" NF_CORE "0" NF_END
    };
    NFPanel pre, post, test;
    char out[NF_PANEL_SIZE];
    CHECK(nf_panel_decode(&pre, a, sizeof(a)) && nf_panel_decode(&post, b, sizeof(b)));
    CHECK(nf_panel_report(out, &pre, &post));
    CHECK(!strcmp(out, "panel=gaokun_cadence endpoint_hz=60 seen=4 gaps=1 late=1 "
                       "vblanks_1_to_6_then_7plus=1/1/0/0/0/0/1 guard_wait_us=12\n"));
    CHECK(nf_panel_report(out, &pre, &pre) && strstr(out, "seen=0 gaps=0 late=0"));
    CHECK(!nf_panel_report(out, &post, &pre) && !strcmp(out, "panel=unknown\n"));
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); ++i) {
        test = post;
        CHECK(!nf_panel_decode(&test, bad[i], strlen(bad[i]) + 1));
        CHECK(!nf_panel_report(out, &pre, &test) && !strcmp(out, "panel=unknown\n"));
    }
    for (size_t i = 0; i < sizeof(a); ++i)
        CHECK(!nf_panel_decode(&test, a, i));
    CHECK(!nf_panel_decode(&test, a, NF_PANEL_SIZE + 1));
    CHECK(!nf_panel_decode(&test, NULL, 0));
    char copy[sizeof(b)];
    memcpy(copy, b, sizeof(b));
    copy[8] = 0;
    CHECK(!nf_panel_decode(&test, copy, sizeof(copy)));
    test = post;
    test.hz = 120;
    CHECK(!nf_panel_report(out, &pre, &test));
    test = post;
    test.guard_us = 0;
    CHECK(!nf_panel_report(out, &pre, &test));
    test = post;
    test.bins[1] = 0;
    test.bins[2] += 3;
    CHECK(!nf_panel_report(out, &pre, &test));
    test = post;
    test.late = pre.late + 5;
    CHECK(!nf_panel_report(out, &pre, &test));
    puts("PASS display confirmations, 64-bit guard timing, counter resets and missing fields");
#undef NF_CORE
#undef NF_END
#undef NF_HEAD
}

int main(void)
{
    steady(60);
    steady(120);
    switched();
    restart_and_second_boundaries();
    stalled();
    jitter();
    ranks();
    invalid_inputs();
    bounds();
    timing_limits();
    percentile_properties();
    mixed_properties();
    half_periods();
    frozen();
    arguments_and_report();
    panel_snapshots();
    return 0;
}
