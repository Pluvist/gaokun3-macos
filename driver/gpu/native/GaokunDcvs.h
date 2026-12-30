// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>

namespace gaokun::telemetry {
struct Counters {
    uint64_t xo, cp, busy;
    uint32_t table, done;
    uint32_t retired = 0;
    uint64_t skew = 0;
    uint32_t resetFence = 0;

    void observeTable(uint32_t fence, uint32_t marker = 0) {
        if (fence > table) table = fence;
        if (fence <= done && fence > retired) retired = fence;
        if (fence == marker) resetFence = fence;
    }
    // The CP can have finished the next table prologue while its IB is
    // still running. Only accept a known switch on this single FIFO.
    bool confirmsReset(uint32_t marker) const {
        return marker == resetFence && marker >= retired &&
               (marker <= done || marker - done == 1);
    }
};
} // namespace gaokun::telemetry

namespace gaokun::dcvs {
// Board-local trial limits, in tenths of a degree. Not the A740 thermal
// curve. The cold HFI table includes off at index 0; never request it.
constexpr unsigned floorLevel = 1;
constexpr unsigned kMaxLevel = 6;
// Verified SC8280XP Adreno 690 HFI OPPs L1..L6 (MHz, matching GaokunGmuAcd.h & dcvsBudget(1..6)).
constexpr uint32_t kLevelMhz[7] = {0u, 270u, 410u, 500u, 547u, 606u, 640u};
constexpr int warm = 600, warmMid = 625, hot = 650, cool = 550;
// Notifications and settled light streams expire at 120 ms. With frame
// budgeting active, bridge 200-300 ms click gaps above the floor without
// extending the lifetime of a delayed input or submit notification.
constexpr uint64_t idleUs = 120000;
constexpr uint64_t kFrameIdleUs = 350000;
constexpr uint64_t kInputFloorHoldUs   = 380000ULL;  // Active human touch/trackpad/drag floor window
constexpr uint64_t kOverBudgetHoldUs   = 320000ULL;  // Over-budget GPU frame floor hold window
constexpr uint64_t kDeafBackoffUs      = 1000000ULL; // Non-GPU-bound stall backoff window (1.0 s)
constexpr unsigned kDeafPollThreshold  = 8u;         // Consecutive stalled polls at cap before backoff
constexpr unsigned kDeafBusyMaxPct     = 15u;        // Only classify deaf when GPU busy < 15%
constexpr uint32_t kDeafFenceMinUs     = 12000u;     // And wait >= 12 ms (non-GPU-bound stall)
constexpr unsigned kInteractiveFloorLv = 4u;         // L4 = 547 MHz interactive/drag floor
constexpr unsigned kHeavyFrameFloorLv  = 5u;         // L5 = 606 MHz over-target single-frame floor
constexpr unsigned kOverBudgetBoostLv  = 6u;         // L6 = 640 MHz deadline-miss boost
constexpr uint32_t kFrameUsClampMax    = 250000u;    // Clamp per-frame sample to 250 ms (overflow guard)
constexpr uint32_t kTarget120Us        = 5600u;      // 120 Hz GPU budget (leaves 2.73 ms for rot+DPU)
constexpr uint32_t kOver120Us          = 7200u;      // 120 Hz imminent flip-miss threshold
constexpr uint32_t kDownTarget120Us    = 4800u;      // 120 Hz predictive step-down hysteresis ceiling
constexpr uint32_t kTarget60Us         = 11200u;     // 60 Hz GPU budget
constexpr uint32_t kOver60Us           = 14400u;     // 60 Hz imminent flip-miss threshold
constexpr uint32_t kDownTarget60Us     = 9600u;      // 60 Hz predictive step-down hysteresis ceiling
enum Reason : unsigned { Quiet, Hold, Demand, Load, Warm, Cooling, Invalid, Shutdown };
struct Decision { unsigned level; Reason reason; };

// Consistent single-writer completion snapshot from NativeLegacyDisplay::gpuWrote.
struct FenceCompleteSnapshot {
    uint32_t completed = 0u; // completed waits (matched 1:1 with sumUs/over8)
    uint32_t sumUs = 0u;     // sum of completed wait durations (us)
    uint32_t over8 = 0u;     // completed waits >= 8000 us
};

// Lock-free single-writer seqlock publishing (completed, sumUs, over8) atomically.
// Writer runs serialized inside NativeLegacyDisplay's IOWorkLoop gate; the DCVS
// worker thread is the sole reader.
struct FenceCompleteCounter {
    uint32_t seq = 0u;
    uint32_t completed = 0u;
    uint32_t sumUs = 0u;
    uint32_t over8 = 0u;

    void record(uint32_t us) {
        const uint32_t s = __atomic_load_n(&seq, __ATOMIC_RELAXED);
        __atomic_store_n(&seq, s + 1u, __ATOMIC_RELAXED);
        __atomic_thread_fence(__ATOMIC_RELEASE);
        __atomic_store_n(&completed, __atomic_load_n(&completed, __ATOMIC_RELAXED) + 1u, __ATOMIC_RELAXED);
        __atomic_store_n(&sumUs, __atomic_load_n(&sumUs, __ATOMIC_RELAXED) + us, __ATOMIC_RELAXED);
        if (us >= 8000u)
            __atomic_store_n(&over8, __atomic_load_n(&over8, __ATOMIC_RELAXED) + 1u, __ATOMIC_RELAXED);
        __atomic_store_n(&seq, s + 2u, __ATOMIC_RELEASE);
    }

    bool snapshot(FenceCompleteSnapshot &out) const {
        for (unsigned tries = 0u; tries < 8u; ++tries) {
            const uint32_t s1 = __atomic_load_n(&seq, __ATOMIC_ACQUIRE);
            if (s1 & 1u) continue;
            const uint32_t c = __atomic_load_n(&completed, __ATOMIC_RELAXED);
            const uint32_t u = __atomic_load_n(&sumUs, __ATOMIC_RELAXED);
            const uint32_t o = __atomic_load_n(&over8, __ATOMIC_RELAXED);
            __atomic_thread_fence(__ATOMIC_ACQUIRE);
            const uint32_t s2 = __atomic_load_n(&seq, __ATOMIC_RELAXED);
            if (s1 == s2) {
                out.completed = c;
                out.sumUs = u;
                out.over8 = o;
                return true;
            }
        }
        return false;
    }
};

// Per-poll delta from NativeLegacyDisplay::gpuWrote atomic completion snapshot.
struct FrameSample {
    uint32_t waits = 0u;   // delta completed waits (matched 1:1 with sumUs/over8)
    uint32_t sumUs = 0u;   // delta completed wait sum (us)
    uint32_t over8 = 0u;   // delta completed waits >= 8000 us
    uint32_t panelHz = 0u; // gaokun_runtime_hz() (120 or 60; 0 -> conservative 60)
    bool enabled = false;  // gated by gk-dcvs-frame (default 1 in kernel; false for legacy unit tests)
};

// Wrap-safe 32-bit delta tracker over FenceCompleteSnapshot.
struct FenceTracker {
    uint32_t prevWaits = 0u;
    uint32_t prevSumUs = 0u;
    uint32_t prevOver8 = 0u;
    bool initialized = false;

    void seed(uint32_t waits, uint32_t sumUs, uint32_t over8) {
        prevWaits = waits;
        prevSumUs = sumUs;
        prevOver8 = over8;
        initialized = true;
    }

    void seed(const FenceCompleteCounter &counter) {
        FenceCompleteSnapshot snap{};
        if (counter.snapshot(snap))
            seed(snap.completed, snap.sumUs, snap.over8);
    }

    FrameSample sample(uint32_t waits, uint32_t sumUs, uint32_t over8,
                       uint32_t panelHz, bool enabled) {
        FrameSample out{};
        out.panelHz = panelHz;
        out.enabled = enabled;
        if (!initialized) {
            seed(waits, sumUs, over8);
            return out;
        }
        out.waits = waits - prevWaits;
        out.sumUs = sumUs - prevSumUs;
        out.over8 = over8 - prevOver8;
        prevWaits = waits;
        prevSumUs = sumUs;
        prevOver8 = over8;
        return out;
    }

    FrameSample sample(const FenceCompleteCounter &counter,
                       uint32_t panelHz, bool enabled) {
        FenceCompleteSnapshot snap{};
        if (!counter.snapshot(snap)) {
            FrameSample out{};
            out.panelHz = panelHz;
            out.enabled = enabled;
            return out;
        }
        return sample(snap.completed, snap.sumUs, snap.over8, panelHz, enabled);
    }
};

// Exact per-completion average from the atomic completion snapshot.
// Because completed, sumUs, and over8 are updated together at wait completion,
// waits == 0 means zero waits completed in this poll (no denom=1 fabrication).
inline uint32_t frameAvgUs(const FrameSample &f) {
    if (!f.waits || !f.sumUs) return 0u;
    const uint32_t avg = f.sumUs / f.waits;
    return avg > kFrameUsClampMax ? kFrameUsClampMax : avg;
}

inline unsigned levelForMhz(uint64_t needMhz) {
    for (unsigned lv = floorLevel; lv <= kMaxLevel; ++lv)
        if (kLevelMhz[lv] >= needMhz) return lv;
    return kMaxLevel;
}

struct Reading { telemetry::Counters c; uint64_t us; };

// Two-anchor telemetry window so an early input/submit wakeup from the idle
// floor can still validate full [minDt, maxDt] CP/XO/GMU counter deltas
// against the older anchor without relaxing any loadPct() invariant.
struct ReadingWindow {
    Reading cur{};
    Reading prev{};

    void reset() {
        cur = {};
        prev = {};
    }

    const Reading *reference(uint64_t nowUs, bool checkCp, uint64_t maxDt = 500000) const {
        const uint64_t minDt = checkCp ? 30000u : 10000u;
        if (nowUs < cur.us) return nullptr;
        if (cur.us && nowUs > cur.us) {
            const uint64_t dt = nowUs - cur.us;
            if (dt >= minDt && dt <= maxDt) return &cur;
        }
        if (prev.us && nowUs > prev.us) {
            const uint64_t dt = nowUs - prev.us;
            if (dt >= minDt && dt <= maxDt) return &prev;
        }
        return nullptr;
    }

    bool canEarlyWake(uint64_t sleepUs, bool checkCp, uint64_t maxDt = 450000) const {
        const uint64_t minDt = checkCp ? 30000u : 10000u;
        if (!cur.us || !prev.us || cur.us <= prev.us) return false;
        const uint64_t span = cur.us - prev.us;
        return span >= minDt && span <= maxDt && sleepUs <= maxDt - span;
    }

    void record(const Reading &sample, bool checkCp) {
        const uint64_t minDt = checkCp ? 30000u : 10000u;
        if (!cur.us || sample.us < cur.us) {
            cur = sample;
            prev = {};
            return;
        }
        if (sample.us - cur.us >= minDt) {
            prev = cur;
            cur = sample;
            return;
        }
        if (prev.us && sample.us > prev.us && sample.us - prev.us >= minDt)
            cur = sample;
    }
};

constexpr unsigned pollIntervalMs(bool checkCp, unsigned level, unsigned misses) {
    if (misses >= 3) return 200u;
    if (checkCp) return level == floorLevel ? 50u : 36u;
    return level == floorLevel ? 25u : 16u;
}

// The Gen6 table prologue resets CP counter SRAM before the user IB.
// GMU busy and XO run independently. Count a proven reset once, even if
// its render timestamp does not arrive until the next sample.
inline bool loadPct(const Reading &a,const Reading &b,unsigned &pct,bool checkCp=true) {
    if(!a.us || b.us<=a.us || b.c.xo<=a.c.xo || b.c.busy<a.c.busy ||
       b.c.done<a.c.done || b.c.table<a.c.table)return false;
    const uint64_t dt=b.us-a.us, ticks=b.c.xo-a.c.xo;
    if(a.c.skew>19200 || b.c.skew>19200 || dt<(checkCp?30000u:10000u) || dt>10000000 || ticks>200000000 ||
       ticks*1000<dt*192*98 || ticks*1000>dt*192*102)return false;
    const uint64_t active=b.c.busy-a.c.busy;
    // The GMU busy read falls between two XO reads. Bound the midpoint
    // error explicitly, including full saturation at the 16 ms cadence.
    if(active>ticks+(a.c.skew+1)/2+(b.c.skew+1)/2)return false;
    if(!checkCp) {
        pct=active>=ticks ? 100 : unsigned(active*100/ticks);
        return true;
    }
    if(b.c.resetFence<a.c.resetFence)return false;
    const auto previous=a.c.resetFence>a.c.done ? a.c.resetFence : a.c.done;
    const auto retired=[&](uint32_t table) {
        return table>previous && table<=b.c.done;
    };
    const uint64_t maxCycles=ticks*696900/19200;
    if(b.c.resetFence>previous || retired(a.c.table) || retired(b.c.table) || retired(b.c.retired)) {
        // The new value is only the post-reset tail, never a cycle delta.
        if(!b.c.cp || b.c.cp>maxCycles)return false;
    } else if(b.c.cp<a.c.cp || (active && b.c.cp==a.c.cp) ||
              b.c.cp-a.c.cp>maxCycles)return false;
    pct=active>=ticks ? 100 : unsigned(active*100/ticks);
    return true;
}

// Cold start and recovery both require three consecutive trustworthy pairs
// with actual GPU work. An idle interval alone cannot authorize a boost.
struct Qualification {
    unsigned good;
    bool progress;

    bool observe(bool valid, bool active) {
        if (!valid) {
            good = 0;
            progress = false;
            return false;
        }
        if (good < 3) ++good;
        progress |= active;
        return good == 3 && progress;
    }
};

// Only newly observed events, in the same monotonic microseconds as step().
// A delayed poll must not grant an old notification a new idle interval.
struct Activity {
    uint64_t submitUs, inputUs;

    static bool fresh(uint64_t eventUs, uint64_t now, uint64_t limitUs = idleUs) {
        return eventUs && eventUs <= now && now - eventUs < limitUs;
    }
    static bool afterIdle(uint64_t eventUs, uint64_t previousUs, uint64_t limitUs = idleUs) {
        return eventUs >= previousUs && eventUs - previousUs >= limitUs;
    }
};

// One 24/30 Hz frame can straddle polls, or two can land in one poll.
// For the light-stream hysteresis only, pool the validated XO and busy
// deltas over spans of at least 120 ms. Never average rounded percentages.
enum class Trend { Normal, HoldFloor, Low };
struct StreamLoad {
    uint64_t ticks, active;
    int64_t priorBalance;
    unsigned lowSpans;
    bool havePrior, mixed;

    Trend observe(const Reading &a, const Reading &b, unsigned level, unsigned pct) {
        // After three quiet spans at floor, let the next >=20% sample
        // respond immediately. The worker resets us on a vote or idle.
        if (level == floorLevel && lowSpans == 3) return Trend::Normal;
        ticks += b.c.xo - a.c.xo;
        active += b.c.busy - a.c.busy;
        constexpr uint64_t span = idleUs * 192 / 10; // 19.2 MHz
        if (ticks >= span) {
            if (active * 100 >= ticks * 12) lowSpans = 0;
            else if (lowSpans < 3) ++lowSpans;
        }
        if (level == floorLevel) {
            // At 20% busy, 5 * active == ticks. Combine the last complete
            // span with the current one. Testing each span separately can
            // starve a growing stream that alternates just below/above 20%.
            const int64_t balance = int64_t(active * 5) - int64_t(ticks);
            bool rising = havePrior && priorBalance + balance >= 0;
            mixed |= pct < 20;
            if (ticks >= span) {
                rising |= !mixed;
                priorBalance = balance;
                havePrior = true;
                ticks = active = 0;
                mixed = false;
            }
            return rising ? Trend::Normal : Trend::HoldFloor;
        }
        // L2: three low spans also qualify when individual frame peaks
        // keep interrupting the ordinary three-poll demotion streak.
        if (ticks >= span) ticks = active = 0;
        return lowSpans == 3 ? Trend::Low : Trend::Normal;
    }
};

struct Policy {
    static constexpr unsigned rearmSamples = 3;
    uint64_t lastDemand;
    unsigned lowSamples, rearm;
    bool cooling;
    // Latched when a continuous low-busy stream demotes 2 -> floorLevel via Load,
    // cleared on idle (Quiet), user input, thermal/invalid reset, or promotion.
    // Prevents 1 <-> 2 oscillation on steady light animations (e.g. blinking cursor).
    bool settledLow;
    // A short frame peak can trigger an early rise, then three low polls
    // undo it. After a load demotion use the original ladder until idle.
    bool backedOff;
    // Confirm a rise after a light (<25%) submit-only sample. A single
    // frame split across polls can otherwise look like a new burst.
    bool lightSample;
    int prevPeak, olderPeak;

    // Frame-budget & interactive hold state (active only when frame.enabled == true).
    uint64_t inputHoldUntilUs = 0ULL;
    uint64_t overBudgetUntilUs = 0ULL;
    uint64_t deafUntilUs = 0ULL;
    unsigned holdFloor = floorLevel;
    unsigned deafStreak = 0u;
    uint32_t lastFrameUs = 0u;
    bool frameBoosted = false;

    // The first counter anchor has no load delta. It can tighten a
    // thermal limit, but cannot count towards releasing one.
    void observeAnchor(bool sensors, int peak) {
        if (!sensors) {
            cooling = true;
            rearm = rearmSamples;
        } else if (peak >= hot) {
            cooling = true;
        } else if (peak > prevPeak) {
            prevPeak = peak;
        }
    }

    // Arm one poll ahead of idle expiry. An isolated submit can otherwise
    // arrive between two floor polls without ever passing through Quiet.
    bool wakeOnSubmit(uint64_t now, uint64_t sleepUs) const {
        return !settledLow || now < lastDemand || sleepUs >= idleUs ||
               now - lastDemand >= idleUs - sleepUs;
    }

    void clearFrameHolds() {
        inputHoldUntilUs = 0ULL;
        overBudgetUntilUs = 0ULL;
        deafUntilUs = 0ULL;
        holdFloor = floorLevel;
        deafStreak = 0u;
        lastFrameUs = 0u;
        frameBoosted = false;
    }

    Decision step(unsigned level, uint64_t now, Activity activity, unsigned busyPct,
                  unsigned sensorMask, int peak, bool valid, Trend trend = Trend::Normal,
                  const FrameSample &frame = {}, unsigned stallCeiling = kMaxLevel) {
        frameBoosted = false;
        if (!valid || sensorMask != 255 || peak <= 0 || peak > 1250 ||
            busyPct > 100 || now < lastDemand) {
            lowSamples = 0;
            lastDemand = 0;
            cooling = true;
            settledLow = false;
            rearm = rearmSamples;
            clearFrameHolds();
            return {floorLevel, Invalid};
        }
        if (peak >= hot) cooling = true;
        if (rearm && peak > cool) rearm = rearmSamples;
        if (peak <= cool) {
            if (rearm) --rearm;
            if (!rearm) cooling = false;
            prevPeak = olderPeak = 0;
        }
        if (cooling) {
            lowSamples = 0;
            lastDemand = 0;
            settledLow = false;
            clearFrameHolds();
            return {floorLevel, Cooling};
        }
        // Tighten immediately. Require three valid readings below each
        // boundary to release it, or a return to the existing cool band.
        int recentPeak = peak > prevPeak ? peak : prevPeak;
        if (olderPeak > recentPeak) recentPeak = olderPeak;
        olderPeak = prevPeak;
        prevPeak = peak;

        // High GPU busy alone (e.g. a stuck CP) never starts a boost.
        const bool input = Activity::fresh(activity.inputUs, now);
        uint64_t latest = input ? activity.inputUs : 0;
        if (Activity::fresh(activity.submitUs, now) && activity.submitUs > latest)
            latest = activity.submitUs;
        const uint64_t limitUs = frame.enabled && level > floorLevel ? kFrameIdleUs : idleUs;
        const bool submitted = latest > lastDemand;
        if (submitted) {
            if (lastDemand && Activity::afterIdle(latest,lastDemand,limitUs)) {
                clearFrameHolds();
                settledLow = false;
                lowSamples = 0;
                level = floorLevel;
            }
            lastDemand = latest;
        }
        if (!Activity::fresh(lastDemand, now, limitUs)) {
            lowSamples = 0;
            settledLow = false;
            clearFrameHolds();
            return {floorLevel, Quiet};
        }
        const unsigned curLv = (level >= floorLevel && level <= kMaxLevel) ? level : floorLevel;
        // Progressive thermal cap: >=62.5 C caps at Level 3 (500 MHz),
        // >=60.0 C caps at Level 4 (547 MHz).
        unsigned cap = kMaxLevel;
        if (recentPeak >= warmMid) cap = 3u;
        else if (recentPeak >= warm) cap = 4u;
        if (curLv > cap) {
            lowSamples = 0;
            settledLow = false;
            deafStreak = 0u;
            return {cap, Warm};
        }

        // Frame-deadline & interactive hold solver (never overrides thermal cap above).
        unsigned activeFloor = floorLevel;
        bool vetoStepDown = false;
        bool frameUrgent = false;
        if (frame.enabled) {
            const bool highRefresh = (frame.panelHz >= 90u);
            bool deafActive = (deafUntilUs && now < deafUntilUs);
            const uint32_t targetUs = highRefresh ? kTarget120Us : kTarget60Us;
            const uint32_t overUs   = highRefresh ? kOver120Us   : kOver60Us;
            const uint32_t downUs   = highRefresh ? kDownTarget120Us : kDownTarget60Us;

            const uint32_t avgUs = frameAvgUs(frame);
            const bool hitOver8 = highRefresh && (frame.over8 > 0u);
            const bool haveFrame = (avgUs > 0u) || hitOver8;
            if (haveFrame) {
                lastFrameUs = (hitOver8 && avgUs < 8000u) ? 8000u : avgUs;
            }

            const auto addSat = [](uint64_t a, uint64_t b) {
                return a > UINT64_MAX - b ? UINT64_MAX : a + b;
            };
            if (input) {
                const uint64_t nextHold = addSat(activity.inputUs, kInputFloorHoldUs);
                if (nextHold > inputHoldUntilUs) inputHoldUntilUs = nextHold;
            }
            if (inputHoldUntilUs && now < inputHoldUntilUs) {
                if (kInteractiveFloorLv > activeFloor) activeFloor = kInteractiveFloorLv;
            }

            if (haveFrame) {
                const uint32_t sampleUs = lastFrameUs;
                if (!deafActive) {
                    // LPM clamps the final vote separately. A worker already at
                    // that ceiling cannot reach a higher thermal cap to prove a stall.
                    const bool atCap = curLv >= cap || curLv >= stallCeiling;
                    const bool nonGpuStall = atCap && (busyPct < kDeafBusyMaxPct) &&
                                             (sampleUs >= kDeafFenceMinUs);
                    if (nonGpuStall) {
                        if (deafStreak < kDeafPollThreshold) ++deafStreak;
                        if (deafStreak >= kDeafPollThreshold) {
                            deafUntilUs = addSat(now, kDeafBackoffUs);
                            deafStreak = 0u;
                            overBudgetUntilUs = 0ULL;
                            holdFloor = floorLevel;
                            deafActive = true;
                        }
                    } else {
                        deafStreak = 0u;
                    }
                }

                if (!deafActive) {
                    const uint64_t denomUs = uint64_t(targetUs) * 100ULL;
                    const uint64_t needMhz = (uint64_t(kLevelMhz[curLv]) * uint64_t(sampleUs) * 110ULL +
                                              denomUs - 1ULL) / denomUs;
                    const unsigned frameAskLv = levelForMhz(needMhz);

                    if (hitOver8 || sampleUs >= overUs) {
                        const unsigned boostLv = frameAskLv > kOverBudgetBoostLv ? frameAskLv : kOverBudgetBoostLv;
                        if (boostLv > activeFloor) activeFloor = boostLv;
                        if (boostLv > holdFloor || now >= overBudgetUntilUs) holdFloor = boostLv;
                        overBudgetUntilUs = addSat(now, kOverBudgetHoldUs);
                        frameUrgent = true;
                        vetoStepDown = true;
                    } else if (sampleUs >= targetUs) {
                        const unsigned boostLv = frameAskLv > kHeavyFrameFloorLv ? frameAskLv : kHeavyFrameFloorLv;
                        if (boostLv > activeFloor) activeFloor = boostLv;
                        if (boostLv > holdFloor || now >= overBudgetUntilUs) holdFloor = boostLv;
                        overBudgetUntilUs = addSat(now, kOverBudgetHoldUs);
                        frameUrgent = true;
                        vetoStepDown = true;
                    } else if (curLv > floorLevel) {
                        // Predictive step-down hysteresis: keep curLv if dropping to curLv-1
                        // would push this frame past downUs (eliminates L5<->L4<->L3 sawtooth).
                        if (uint64_t(kLevelMhz[curLv]) * uint64_t(sampleUs) >
                            uint64_t(kLevelMhz[curLv - 1u]) * uint64_t(downUs)) {
                            vetoStepDown = true;
                        }
                    }
                }
            } else {
                // Only genuinely consecutive stalled polls count toward deaf backoff;
                // a no-wait/healthy poll breaks any prior stall streak.
                deafStreak = 0u;
            }

            if (!deafActive && overBudgetUntilUs && now < overBudgetUntilUs) {
                if (holdFloor > activeFloor) activeFloor = holdFloor;
            } else {
                holdFloor = floorLevel;
            }
            if (activeFloor >= curLv && activeFloor > floorLevel) {
                vetoStepDown = true;
            }
        }

        // Full-ladder asymmetric step-down (6->5->4->3->2->1) so low-busy
        // desktop animations (cursor blink, status bar) never hover at Level 4.
        // Active user input resets the L2 -> floorLevel demotion streak so a
        // touch/trackpad contact never drops to Level 1 on the input sample
        // itself (thermal caps above have already run and are never bypassed).
        const bool wouldLow = (curLv == 6 && busyPct < 42) ||
                              (curLv == 5 && busyPct < 32) ||
                              (curLv == 4 && busyPct < 24) ||
                              (curLv == 3 && busyPct < 18) ||
                              (curLv == 2 && busyPct < 12 && !input);
        const bool low = wouldLow && !vetoStepDown;
        if (wouldLow && vetoStepDown) frameBoosted = true;
        if (curLv == floorLevel && !settledLow) backedOff = false;
        const bool fast = !backedOff && (input || !lightSample);
        lightSample = !input && busyPct < 25;
        lowSamples = low ? lowSamples + 1 : 0;
        if (lowSamples >= 3 || (curLv == 2 && low && trend == Trend::Low)) {
            lowSamples = 0;
            backedOff = true;
            if (curLv <= 2) {
                settledLow = true;
                return {floorLevel, Load};
            }
            return {curLv - 1, Load};
        }
        if (!submitted) {
            if (frameUrgent && activeFloor > curLv) {
                const unsigned target = activeFloor > cap ? cap : activeFloor;
                if (target > curLv) {
                    settledLow = false;
                    frameBoosted = true;
                    return {target, activeFloor > cap ? Warm : Demand};
                }
            }
            return {curLv, cap < kMaxLevel && curLv == cap ? Warm : Hold};
        }
        unsigned want = curLv;
        Reason why = Hold;
        if (curLv == floorLevel) {
            if (!settledLow || input) {
                // Fresh wake from idle/quiet or explicit user input: instant boost.
                settledLow = false;
                const unsigned wake = input && !backedOff ? 15u : 25u;
                want = busyPct >= 60 ? 5u : (busyPct >= wake ? 4u : 2u);
                why = Demand;
            } else if (busyPct >= 60) {
                settledLow = false;
                want = 5u;
                why = Load;
            } else if (busyPct >= 30) {
                settledLow = false;
                want = 4u;
                why = Load;
            } else if (busyPct >= 20 && trend != Trend::HoldFloor) {
                // Sustained stream demoted 2->1 (<12%): require >=20% hysteresis
                // margin before re-promoting 1->2 so steady light streams stay at floor.
                settledLow = false;
                want = 2u;
                why = Load;
            } else {
                want = floorLevel;
                why = Hold;
            }
        } else {
            settledLow = false;
            if (busyPct >= 75 && curLv < kMaxLevel) {
                want = curLv + 2u > kMaxLevel ? kMaxLevel : curLv + 2u;
                why = Load;
            } else if (curLv == 2 && fast && busyPct >= 40) {
                // Must precede the generic step to avoid an inversion at 52%.
                want = 4u;
                why = Load;
            } else if ((busyPct >= 52 && curLv < kMaxLevel) ||
                       (curLv == 4 && fast && busyPct >= 44)) {
                want = curLv + 1u;
                why = Load;
            } else if (curLv == 2 && busyPct >= (fast ? 28u : 30u)) {
                want = 3u;
                why = Load;
            } else if (curLv == 3 && busyPct >= 40) {
                want = 4u;
                why = Load;
            }
        }
        const unsigned effFloor = activeFloor > cap ? cap : activeFloor;
        if (effFloor > want) {
            settledLow = false;
            want = effFloor;
            why = activeFloor > cap ? Warm : Demand;
            frameBoosted = true;
        }
        if (want > cap) return {cap, Warm};
        return {want, why};
    }
};

// SC8280XP A690 Low Power Mode soft ceiling: Level 3 = 500 MHz (SVS_L1 = 192),
// 3 ARC voltage corners below L6 NomL1 (320) while retaining 78% peak clock and
// smooth 120 Hz glass compositing (~2.58 ms avg). Strictly subordinated to lower
// thermal (Warm/Cooling), Quiet, and Invalid decisions.
constexpr unsigned kLowPowerMaxLevel = 3u;

inline Decision clampDecisionForLowPower(Decision d, bool lowPower,
                                         unsigned cap = kLowPowerMaxLevel) {
    if (!lowPower) return d;
    const unsigned bound = cap < floorLevel ? floorLevel : (cap > 6u ? 6u : cap);
    if (d.level > bound) d.level = bound;
    return d;
}
} // namespace gaokun::dcvs
