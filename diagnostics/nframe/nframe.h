// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef NFRAME_H
#define NFRAME_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define NF_MAX_SECONDS 600
#define NF_REPORT_SIZE 768

// Zero-initialize, setting only intervals_ms and capacity. One serial producer.
typedef struct {
    double *intervals_ms;
    size_t capacity, count, overflow;
    size_t callbacks, invalid_arrivals, invalid_timing;
    size_t comparable, period_changes, long_intervals, target_gaps;
    uint64_t missed_estimate;
    double arrival, timestamp, target, period;
    bool adjacent, have_timing;
} NFStats;

typedef struct {
    double p50, p95, p99, max;
} NFMilliseconds;

// All inputs in seconds. arrival is taken at callback entry. The other two
// are CADisplayLink.timestamp and .targetTimestamp, never sample arrival times.
void nf_observe(NFStats *s, double arrival, double timestamp, double target);
// Sorts the caller's buffer in place after collection. False means no intervals.
bool nf_summary(NFStats *s, NFMilliseconds *out);

// Returns the capture duration in seconds, or zero on invalid arguments.
int nf_seconds(int argc, const char *const argv[]);
// Formats a complete snapshot after stopping, including missing-data markers.
bool nf_format_report(char out[NF_REPORT_SIZE], NFStats *s, int seconds, double elapsed);

// A read-only snapshot of GaokunDpuPacked.h LatchIntervals. Only the
// callback process needs AppKit. This decoder is also used by host tests.
#define NF_PANEL_SIZE 512
typedef struct {
    uint32_t hz, seen, gaps, late, bins[7];
    uint64_t guard_us;
} NFPanel;
bool nf_panel_decode(NFPanel *out, const char *data, size_t length);
bool nf_panel_report(char out[NF_PANEL_SIZE], const NFPanel *pre, const NFPanel *post);

#endif
