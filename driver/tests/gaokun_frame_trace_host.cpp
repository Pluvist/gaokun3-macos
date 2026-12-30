// SPDX-License-Identifier: BSD-2-Clause-Patent
// Only synthetic observations. Link the production bridge as a separate TU.
#undef NDEBUG
#include <algorithm>
#include <cassert>
#include <chrono>
#include <cstdio>
#include <cstring>
#include "GaokunFrameTrace.h"

extern "C" void gaokun_frame_trace_enable();
extern "C" void gaokun_frame_trace_submit(uint32_t);
extern "C" void gaokun_frame_trace_fence(uint32_t);
extern "C" void gaokun_frame_trace_copy(bool, bool, uint32_t, uint64_t);
extern "C" unsigned gaokun_frame_trace_sample(char (*)[96]);

static uint64_t ticks, reads, conversions;
uint64_t mach_absolute_time() { ++reads; return ticks; }
void absolutetime_to_nanoseconds(uint64_t value, uint64_t *ns) {
    ++conversions;
    *ns = value;
}

using Clock = std::chrono::steady_clock;
static double elapsed(Clock::time_point start) {
    return std::chrono::duration<double, std::nano>(Clock::now() - start).count();
}

static uint32_t limit(uint64_t us) {
    return static_cast<uint32_t>(std::min<uint64_t>(us, UINT32_MAX));
}

// Continue from the full, valid ring. A long uptime must not saturate short
// intervals, and a sum can overflow even if each component fits in 32 bits.
static bool mixedWindow(unsigned lastTicket) {
    constexpr uint64_t stages[][3] = {
        {1, 1, 2},                         // 4 us
        {UINT32_MAX - 3U, 1, 1},           // UINT32_MAX - 1
        {1ULL << 31, (1ULL << 31) - 1, 4} // UINT32_MAX + 4
    };
    ticks = UINT64_MAX - 10000000000000ULL;
    for (unsigned i = 0; i < 256; ++i) {
        const unsigned ticket = lastTicket + 1 + i;
        ticks += 1000;
        gaokun_frame_trace_submit(ticket);
        if (i > 3) continue; // 252 submissions with no later stages
        if (i == 3) {
            ticks += 2000;
            gaokun_frame_trace_fence(ticket);
            ticks += 1000;
            gaokun_frame_trace_copy(true, true, ticket, ticks - 2000); // start before fence
            continue;
        }
        ticks += stages[i][0] * 1000;
        gaokun_frame_trace_fence(ticket);
        ticks += stages[i][1] * 1000;
        const uint64_t before = ticks;
        ticks += stages[i][2] * 1000;
        gaokun_frame_trace_copy(true, true, ticket, before);
    }
    char rows[4][96]{}, expected[96];
    // The initial UINT32_MAX warm-up ticket adds one accepted observation.
    snprintf(expected, sizeof(expected), "FT0 on=1 acc=%u complete=3 partial=253 evict=%u",
             lastTicket + 257, lastTicket + 1);
    const bool window = gaokun_frame_trace_sample(rows) != 4 || strcmp(rows[0], expected) ||
        strcmp(rows[1], "FT1 rej=0,0 wrap=1 skip=0 eP=0 ord=1") ||
        strcmp(rows[2], "FT2 p50=4294967294 p95=4294967294 p99=4294967294 max=4294967295") ||
        strcmp(rows[3], "FT3 gpu50=2147483648 copy50=2");
    if (window) printf("mixed %.95s | %.95s | %.95s | %.95s\n", rows[0], rows[1], rows[2], rows[3]);

    // Evict the entire mixed window. A late completion cannot revive a slot.
    for (unsigned i = 0; i < 256; ++i) {
        ticks += 1000;
        gaokun_frame_trace_submit(lastTicket + 257 + i);
    }
    gaokun_frame_trace_fence(lastTicket + 5);
    gaokun_frame_trace_copy(true, true, lastTicket + 5, ticks);
    memset(rows, '#', sizeof(rows));
    snprintf(expected, sizeof(expected), "FT0 on=1 acc=%u complete=0 partial=256 evict=%u",
             lastTicket + 513, lastTicket + 257);
    const bool turnover = gaokun_frame_trace_sample(rows) != 3 || strcmp(rows[0], expected) ||
        strcmp(rows[1], "FT1 rej=0,0 wrap=1 skip=0 eP=253 ord=0") ||
        strcmp(rows[2], "FT2 unavailable complete=0") || rows[3][0] != '#';
    if (turnover) printf("mixed turnover %.95s | %.95s | %.95s\n", rows[0], rows[1], rows[2]);
    printf("mixed errors=%u window=%u turnover=%u\n", unsigned(window || turnover),
           unsigned(window), unsigned(turnover));
    return window || turnover;
}

int main() {
    constexpr unsigned width = 256, windows = 256, frames = width * windows;
    constexpr uint64_t wrap = 1ULL << 32;
    char rows[5][96];
    memset(rows, '#', sizeof(rows));
    auto start = Clock::now();
    for (unsigned i = 1; i <= frames; ++i) {
        gaokun_frame_trace_submit(i);
        gaokun_frame_trace_fence(i);
        gaokun_frame_trace_copy(true, true, i, 1);
    }
    const double off = elapsed(start) / frames;
    assert(!gaokun_frame_trace_sample(rows) && !reads && !conversions);
    for (auto &row : rows) for (char c : row) assert(c == '#');
    gaokun_frame_trace_enable();
    assert(!gaokun_frame_trace_sample(nullptr));
    assert(gaokun_frame_trace_sample(rows) == 3 && rows[3][0] == '#');
    assert(!strcmp(rows[0], "FT0 on=1 acc=0 complete=0 partial=0 evict=0"));
    assert(!strcmp(rows[2], "FT2 unavailable complete=0"));

    // A sub-microsecond boundary, duplicate observation and failed copies.
    ticks = 999;
    gaokun_frame_trace_submit(UINT32_MAX);
    ticks = 1000;
    gaokun_frame_trace_fence(UINT32_MAX);
    gaokun_frame_trace_copy(true, true, UINT32_MAX, 2000);
    ticks = 2000;
    gaokun_frame_trace_fence(UINT32_MAX);
    gaokun_frame_trace_copy(false, true, UINT32_MAX, 1999);
    gaokun_frame_trace_copy(true, false, UINT32_MAX, 1999);
    gaokun_frame_trace_copy(true, true, 0, 1999);
    assert(gaokun_frame_trace_sample(rows) == 3);
    assert(reads == 4 && conversions == 5);
    assert(!strcmp(rows[0], "FT0 on=1 acc=1 complete=0 partial=1 evict=0"));
    gaokun_frame_trace_copy(true, true, UINT32_MAX, 1999);
    assert(gaokun_frame_trace_sample(rows) == 4);
    assert(!strcmp(rows[2], "FT2 p50=2 p95=2 p99=2 max=2"));
    assert(!strcmp(rows[3], "FT3 gpu50=1 copy50=1"));

    // A full window at a time. Sort the 64-bit reference before narrowing.
    uint64_t totals[width], waits[width], copies[width];
    unsigned badTotal = 0, badStages = 0;
    double on = 0, sample = 0;
    reads = conversions = 0;
    for (unsigned w = 0; w < windows; ++w) {
        start = Clock::now();
        for (unsigned j = 0; j < width; ++j) {
            const unsigned ticket = w * width + j + 1;
            // Window 6 mixes eight slow frames with ordinary observations.
            const uint64_t wait = w == 1 ? UINT32_MAX : w == 2 ? wrap :
                                  w == 3 ? 3 * wrap + 17 : w == 6 && j >= 248 ? wrap + 1 :
                                  (ticket * 37U) % 8191U;
            const uint64_t lag = w == 4 ? wrap + 5 : w <= 3 ? 0 : j % 17U;
            const uint64_t copy = w == 5 ? wrap + 7 : w <= 3 ? 0 : (ticket * 13U) % 991U;
            waits[j] = wait;
            copies[j] = copy;
            totals[j] = wait + lag + copy;
            ticks += 1000;
            gaokun_frame_trace_submit(ticket);
            ticks += 1000 * wait;
            gaokun_frame_trace_fence(ticket);
            ticks += 1000 * lag;
            const uint64_t before = ticks;
            ticks += 1000 * copy;
            gaokun_frame_trace_copy(true, true, ticket, before);
        }
        on += elapsed(start);
        start = Clock::now();
        assert(gaokun_frame_trace_sample(rows) == 4);
        sample += elapsed(start);
        for (unsigned r = 0; r < 4; ++r) assert(memchr(rows[r], 0, 96));
        for (char c : rows[4]) assert(c == '#');
        char expected[96];
        snprintf(expected, sizeof(expected), "FT0 on=1 acc=%u complete=256 partial=0 evict=%u",
                 (w + 1) * width + 1, w * width + 1);
        assert(!strcmp(rows[0], expected));
        assert(!strcmp(rows[1], "FT1 rej=0,0 wrap=1 skip=0 eP=0 ord=0"));
        std::sort(totals, totals + width);
        std::sort(waits, waits + width);
        std::sort(copies, copies + width);
        snprintf(expected, sizeof(expected), "FT2 p50=%u p95=%u p99=%u max=%u",
                 limit(totals[127]), limit(totals[242]), limit(totals[252]), limit(totals[255]));
        if (strcmp(rows[2], expected)) {
            if (badTotal++ == 0) printf("first mismatch: %s, expected %s\n", rows[2], expected);
        }
        snprintf(expected, sizeof(expected), "FT3 gpu50=%u copy50=%u",
                 limit(waits[127]), limit(copies[127]));
        if (strcmp(rows[3], expected)) ++badStages;
    }
    assert(reads == 3ULL * frames && conversions == 4ULL * frames);
    using gaokun::trace::FrameRecord;
    const FrameRecord record{1, 0, 1, 0, 1, wrap + 6, wrap + 9, FrameRecord::kStageComplete};
    assert(record.complete() && record.gpuWaitUs() == 1 && record.copyDurUs() == 3);
    const bool badLag = record.queueLagUs() != UINT32_MAX;
    printf("frames=%u windows=%u disabled_clock=0 enabled_clock=%llu conversions=%llu "
           "FT2_errors=%u FT3_errors=%u lag_error=%u\n", frames, windows,
           (unsigned long long)reads, (unsigned long long)conversions, badTotal, badStages, unsigned(badLag));
    printf("host ns: disabled/frame=%.2f enabled/frame=%.2f snapshot=%.2f\n",
           off, on / frames, sample / windows);
    const bool badMixed = mixedWindow(frames);
    return badTotal || badStages || badLag || badMixed;
}
