// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure C++ host-testable helper for AGXAccelerator PerformanceStatistics.
// Publishes only hardware-measured device GMU utilization, pool memory counters,
// and recovery count, with bounded expiry on consecutive or aged invalid samples.
#pragma once
#include <stdint.h>
#include "GaokunDcvs.h"

namespace gaokun::perfstats {

constexpr uint64_t kPublishIntervalUs = 500000ULL;  // 2 Hz max IORegistry churn
constexpr uint32_t kMaxInvalidHold    = 3u;         // matches DCVS 3-miss recheck
constexpr uint64_t kInvalidExpireUs   = 1500000ULL; // 1.5 s max hold on stale busy
constexpr uint64_t kMaxReadSkewTicks = 19200ULL;   // 1 ms bracket in readCounters

struct Snapshot {
    uint32_t deviceUtilPct = 0u;
    bool     utilValid     = false;
    uint64_t inUseBytes    = 0ULL;
    uint64_t allocBytes    = 0ULL;
    uint32_t recoveryCount = 0u;
};

// Percentage numerator and denominator. A zero denominator is an invalid
// observation, never an idle reading.
struct Utilization {
    uint64_t sum = 0;
    uint32_t count = 0;

    // loadPct validates a full interval, sometimes from the older anchor on
    // early wake. Only the tail since the latest read is new to statistics.
    static Utilization interval(const dcvs::Reading &last, const dcvs::Reading &now,
                                bool valid) {
        if (!valid || !last.us || now.us <= last.us || now.c.xo <= last.c.xo ||
            now.c.busy < last.c.busy || last.c.skew > kMaxReadSkewTicks ||
            now.c.skew > kMaxReadSkewTicks)
            return {};
        const uint64_t dt = now.us - last.us;
        const uint64_t ticks = now.c.xo - last.c.xo;
        const uint64_t active = now.c.busy - last.c.busy;
        const uint64_t skew = (last.c.skew + 1) / 2 + (now.c.skew + 1) / 2;
        // An older reference can mask a bad short tail. Apply loadPct's
        // 19.2 MHz +/-2% bound with the measured XO midpoint uncertainty.
        if (dt > 10000000 || ticks > 200000000 || active > ticks + skew ||
            (ticks + skew) * 1000 < dt * 192 * 98 ||
            ticks * 1000 > dt * 192 * 102 + skew * 1000) return {};
        // The busy read can precede the XO midpoint, then catch up on the
        // next read. Clipping each delta loses that work. Cap the window.
        return {active * 100, uint32_t(ticks)};
    }
};

struct Tracker {
    uint64_t lastPublishUs  = 0ULL;
    uint64_t lastValidUs    = 0ULL;
    uint64_t lastSeenUs     = 0ULL;
    uint64_t windowSum      = 0ULL;
    uint32_t windowCount    = 0u;
    uint32_t lastUtilPct    = 0u;
    uint32_t invalidStreak  = 0u;
    bool     hasValidUtil   = false;
    bool     initialized    = false;

    // Round only once, after summing the valid busy and elapsed XO ticks.
    // Preserve small non-zero hardware busy windows
    // (>= 1%) so Activity Monitor's per-process % GPU scaling never aliases a
    // bursty 500 ms window to 0%.
    static uint32_t computeWindowAvg(uint64_t sum, uint32_t count) {
        if (count == 0u || sum == 0ULL) return 0u;
        if (sum >= uint64_t(count) * 100) return 100u;
        uint64_t avg = (sum + (uint64_t(count) / 2ULL)) / uint64_t(count);
        if (avg == 0ULL) avg = 1ULL;
        return static_cast<uint32_t>(avg);
    }

    // Equal-weight percentages for sources without raw counters.
    bool observe(unsigned busyPct, bool busyValid, uint64_t nowUs,
                 uint32_t poolUsedMiB, uint64_t poolBytes, uint32_t recoveries,
                 Snapshot &out, bool force = false) {
        const Utilization value{busyPct > 100u ? 100u : busyPct, 1u};
        return observe(busyValid ? value : Utilization{}, nowUs, poolUsedMiB,
                       poolBytes, recoveries, out, force);
    }

    // Advance utilization state on every DCVS sample so hardware XOCLK_0
    // readings, invalid-sample streaks, and expiry age are integrated across
    // the full 500 ms IORegistry publish window instead of point-sampled.
    // Returns true if the caller should publish a new PerformanceStatistics dict.
    bool observe(Utilization value, uint64_t nowUs,
                 uint32_t poolUsedMiB, uint64_t poolBytes, uint32_t recoveries,
                 Snapshot &out, bool force = false) {
        // A discontinuous clock cannot share a deadline or counter window.
        if (initialized && nowUs < lastSeenUs) *this = {};
        lastSeenUs = nowUs;
        const bool wasValid = hasValidUtil;
        if (value.count) {
            // A valid first sample after a full window without measurements
            // must not revive partial work from before the gap.
            if (hasValidUtil && nowUs - lastValidUs >= kPublishIntervalUs) {
                windowSum = 0;
                windowCount = 0;
            }
            if (value.count <= UINT32_MAX - windowCount) {
                // Keep validated skew but bound malformed inputs. Even at
                // one contribution per tick the window sum cannot exceed
                // UINT32_MAX * (1 + 19200) * 100, well within uint64_t.
                const uint64_t full = uint64_t(value.count) * 100;
                windowSum += value.sum > full + kMaxReadSkewTicks * 100 ? full : value.sum;
                windowCount += value.count;
            }
            hasValidUtil = true;
            invalidStreak = 0u;
            lastValidUs = nowUs;
        } else if (hasValidUtil) {
            ++invalidStreak;
            const bool aged = (nowUs >= lastValidUs && (nowUs - lastValidUs) >= kInvalidExpireUs);
            if (invalidStreak >= kMaxInvalidHold || aged) {
                hasValidUtil = false;
                lastUtilPct = 0u;
                windowSum = 0ULL;
                windowCount = 0u;
            }
        }

        const bool expiredNow = wasValid && !hasValidUtil;
        const bool due = force || !initialized || expiredNow ||
                         (nowUs >= lastPublishUs && (nowUs - lastPublishUs) >= kPublishIntervalUs);
        if (!due) return false;

        if (hasValidUtil && windowCount > 0u) {
            lastUtilPct = computeWindowAvg(windowSum, windowCount);
            windowSum = 0ULL;
            windowCount = 0u;
        }

        initialized = true;
        lastPublishUs = nowUs;
        out.deviceUtilPct = hasValidUtil ? lastUtilPct : 0u;
        out.utilValid     = hasValidUtil;
        out.inUseBytes    = uint64_t(poolUsedMiB) << 20;
        out.allocBytes    = out.inUseBytes > poolBytes ? out.inUseBytes : poolBytes;
        out.recoveryCount = recoveries;
        return true;
    }
};

} // namespace gaokun::perfstats
