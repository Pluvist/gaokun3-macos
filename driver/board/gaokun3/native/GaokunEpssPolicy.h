// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>
#include "GaokunEpss.h"

// SC8280XP EPSS dynamic frequency governor (pure C++, host-testable).
// Combines:
//   - 6-gear hardware LUT ladder (built via slotCeil, excluding single-core boost)
//   - 120 Hz / 60 Hz frame-deadline closed loop + input pre-boost + CPU busy EWMA
//   - Progressive CPU/GPU joint thermal caps with 2.5 C release hysteresis
//   - GPU-priority thermal yield (caps CPU to Gear 3 when GPU is heavy & >=57.5 C)
//   - Hardware LMh anti-windup (freezes Burst chase when observedBig < requestedBig)
//   - Panel-off standby with instant early wake on unblank
namespace gkepss {

constexpr unsigned kGearCount            = 6u;
constexpr unsigned kQuietGear            = 0u; // ~0.80 / 0.90 GHz + L3 floor
constexpr unsigned kLightGear            = 1u; // ~1.11 / 1.29 / 1.27 GHz
constexpr unsigned kBalancedGear         = 2u; // ~1.45 / 1.55 / 1.48 GHz
constexpr unsigned kNormalGear           = 3u; // ~1.67 / 1.75 / 1.69 GHz (GPU thermal yield cap)
constexpr unsigned kForegroundGear       = 4u; // ~2.11 / 2.40 / 1.69 GHz (interactive / gkfq=2 pin)
constexpr unsigned kBurstGear            = 5u; // max valid all-core LUT (cool & non-LMh only)

constexpr uint32_t kFrame120GapMaxUs     = 11500u;
constexpr uint32_t kFrame120TargetUs     = 5800u;
constexpr uint32_t kFrame120OverUs       = 7200u;
constexpr uint32_t kFrame60TargetUs      = 11500u;
constexpr uint32_t kFrame60OverUs        = 14500u;
constexpr uint32_t kCalmFrameCount       = 4u;
constexpr uint32_t kBurstReleaseFrames   = 4u;

constexpr uint64_t kInputBoostHoldMs        = 320u;
constexpr uint64_t kLegacyInputBoostHoldMs  = 150u;
constexpr uint64_t kUnblankBoostHoldMs      = 600u;
constexpr uint64_t kFrameBoostHoldMs     = 500u;
constexpr uint64_t kLoadBoostHoldMs      = 500u;
constexpr uint64_t kNormalCooldownMs     = 1200u;
constexpr uint64_t kQuietFrameIdleMs     = 100u;
constexpr uint64_t kQuietStepDecayMs     = 60u;
constexpr uint64_t kUnmeasuredStepDecayMs = 120u;

// Progressive joint CPU/GPU thermal cap thresholds (0.1 C) with 2.5 C release hysteresis.
constexpr uint32_t kThermCap4Enter       = 610u; // >= 61.0 C -> cap Gear 4
constexpr uint32_t kThermCap4Exit        = 585u;
constexpr uint32_t kThermCap3Enter       = 650u; // >= 65.0 C -> cap Gear 3
constexpr uint32_t kThermCap3Exit        = 625u;
constexpr uint32_t kThermCap2Enter       = 690u; // >= 69.0 C -> cap Gear 2
constexpr uint32_t kThermCap2Exit        = 665u;
constexpr uint32_t kThermCap1Enter       = 730u; // >= 73.0 C -> cap Gear 1 (hot)
constexpr uint32_t kThermCap1Exit        = 705u;

// GPU-priority thermal yield: when Adreno 690 runs heavy (Level >= 5) near its
// 60.0 C Warm wall while CPU flush isn't bottlenecked, cap CPU at Gear 3.
constexpr uint32_t kGpuYieldLevel        = 5u;
constexpr uint32_t kGpuYieldTempEnter    = 575u; // 57.5 C
constexpr uint32_t kGpuYieldTempExit     = 555u; // 55.5 C
constexpr uint32_t kGpuYieldFlushMaxUs   = 2500u;
constexpr uint32_t kGpuYieldFlushRelease = 3500u;

// Hardware LMh anti-windup delta (kHz) and latched backoff cooldown (ms).
constexpr uint32_t kLmhGapKHz            = 100000u;
constexpr uint64_t kLmhHoldMs            = 1000u;
constexpr uint64_t kLmhMaxHoldMs         = 4000u;
constexpr uint64_t kLmhProbeWindowMs     = 200u;

// Measured via host_statistics(HOST_CPU_LOAD_INFO) across all 8 cores (0..1000).
// True desktop idle on SC8280XP measures ~67-80 permille; 1 full core adds +125.
constexpr uint32_t kNormalEnterPermille  = 125u;
constexpr uint32_t kNormalExitPermille   = 95u;
constexpr uint32_t kBoostEnterPermille   = 190u;
constexpr uint32_t kBurstEnterPermille   = 280u;
constexpr uint32_t kStandbyBusyPermille  = 300u;
constexpr uint32_t kStandbyExitPermille  = 160u;
constexpr uint64_t kStandbyHoldMs        = 600u;
constexpr uint32_t kMinTickWindow        = 16u;

// Per-cluster recount sampler thresholds (SC8280XP: cpu0..3 E, cpu4..7 P).
constexpr unsigned kMaxLogicalCpus       = 8u;
constexpr unsigned kClusterSplitCpu      = 4u;
constexpr uint64_t kMinClusterMachWindow = 100000ULL; // ~4.2 ms at 24 MHz
constexpr uint32_t kClusterMaxStalePolls = 5u;        // expire after 5 stale polls
constexpr uint64_t kClusterStaleExpireMs = 250u;      // or 250 ms without fresh deltas
constexpr uint32_t kPMaxBurstPermille            = 880u;
constexpr uint32_t kPAvgBurstPermille            = 550u;
constexpr uint32_t kPMaxInteractiveBurstPermille = 620u;
constexpr uint32_t kPAvgInteractiveBurstPermille = 240u;
constexpr uint32_t kPMaxFgPermille               = 700u;
constexpr uint32_t kPAvgFgPermille       = 350u;
constexpr uint32_t kPMaxNormalPermille   = 450u;
constexpr uint32_t kPAvgNormalPermille   = 200u;
constexpr uint32_t kPMaxBalPermille      = 250u;
constexpr uint32_t kPAvgBalPermille      = 120u;
constexpr uint32_t kEAvgFgPermille       = 700u;
constexpr uint32_t kEMaxFgPermille       = 950u;
constexpr uint32_t kEAvgNormalPermille   = 480u;
constexpr uint32_t kEMaxNormalPermille   = 880u;
constexpr uint32_t kEAvgBalPermille      = 300u;
constexpr uint32_t kEMaxBalPermille      = 800u;
constexpr uint32_t kEAvgLightPermille    = 220u;
constexpr uint32_t kSingleCoreBurstTicks = 2u;

struct GearTarget {
    unsigned eSlot = 0, pSlot = 0, lSlot = 0;
    unsigned eKHz = 0, pKHz = 0, lKHz = 0;
};

struct PerfLadder {
    GearTarget gear[kGearCount]{};
    bool valid = false;

    bool build(const Table &little, const Table &big, const Table &l3) {
        valid = false;
        if (!little.count || !big.count || !l3.count) return false;
        const unsigned lFloor = l3.original[0] < l3.count ? l3.original[0] : 0u;
        const unsigned lFloorKHz = l3.level[lFloor];
        if (!lFloorKHz) return false;

        constexpr struct { unsigned e, p, l; } kTargets[kGearCount] = {
            { 800000u,  900000u, 1267200u}, // Gear 0: Quiet / energy-knee idle
            {1113600u, 1286400u, 1267200u}, // Gear 1: Light desktop / thermal floor
            {1450000u, 1550000u, 1480000u}, // Gear 2: Balanced
            {1670400u, 1747200u, 1689600u}, // Gear 3: Normal / GPU thermal yield cap
            {2112000u, 2400000u, 1689600u}, // Gear 4: Foreground / interactive / gkfq=2
            {      0u,       0u, 1689600u}, // Gear 5: Burst (max valid all-core LUT slot)
        };
        for (unsigned g = 0; g < kGearCount; ++g) {
            const int es = (g == kBurstGear) ? little.maxValidSlot() : little.slotCeil(kTargets[g].e);
            const int ps = (g == kBurstGear) ? big.maxValidSlot()    : big.slotCeil(kTargets[g].p);
            const int lsRaw = (g == kQuietGear) ? int(lFloor) : l3.slotCeil(kTargets[g].l);
            if (es < 0 || ps < 0 || lsRaw < 0) return false;
            const unsigned ls = unsigned(lsRaw) > lFloor ? unsigned(lsRaw) : lFloor;
            if (ls >= l3.count || !little.level[es] || !big.level[ps] || !l3.level[ls]) return false;
            gear[g] = {unsigned(es), unsigned(ps), ls, little.level[es], big.level[ps], l3.level[ls]};
        }
        valid = true;
        return true;
    }
};

struct CpuTicks {
    uint32_t user = 0;
    uint32_t sys = 0;
    uint32_t idle = 0;
    uint32_t nice = 0;
};

struct CpuSampler {
    bool initialized = false;
    bool hasSample = false;
    CpuTicks prev{};
    uint32_t lastBusyPermille = 0;

    uint32_t update(const CpuTicks &cur) {
        if (!initialized) {
            initialized = true;
            prev = cur;
            lastBusyPermille = 0;
            return 0;
        }
        const uint64_t dUser = uint32_t(cur.user - prev.user);
        const uint64_t dSys  = uint32_t(cur.sys  - prev.sys);
        const uint64_t dIdle = uint32_t(cur.idle - prev.idle);
        const uint64_t dNice = uint32_t(cur.nice - prev.nice);
        const uint64_t busy  = dUser + dSys + dNice;
        const uint64_t total = busy + dIdle;
        // CpuLoad expires the baseline after 500 ms. Even eight 24 MHz
        // clocks cannot advance half a 32-bit range in that window. Rebase
        // a discontinuity instead of turning a small rewind into a burst.
        if (total > UINT32_MAX / 2u) {
            prev = cur;
            hasSample = false;
            lastBusyPermille = 0;
            return 0;
        }
        if (total < kMinTickWindow) return lastBusyPermille;
        prev = cur;
        const uint32_t raw = uint32_t((busy * 1000ULL + total / 2ULL) / total);
        if (!hasSample) {
            hasSample = true;
            lastBusyPermille = raw;
        } else {
            lastBusyPermille = (lastBusyPermille + raw + 1u) / 2u;
        }
        return lastBusyPermille;
    }
};

struct ClusterBusySample {
    uint32_t eAvgPermille = 0;
    uint32_t eMaxCorePermille = 0;
    uint32_t pAvgPermille = 0;
    uint32_t pMaxCorePermille = 0;
    uint32_t totalAvgPermille = 0;
    bool valid = false;
    bool fresh = false;
};

struct ClusterBusySampler {
    uint8_t seenMask = 0;
    bool hasSample = false;
    uint32_t stalePolls = 0;
    uint64_t lastFreshMs = 0;
    uint64_t prevBusy[kMaxLogicalCpus]{};
    uint64_t prevIdle[kMaxLogicalCpus]{};
    ClusterBusySample last{};

    void resetSample() {
        hasSample = false;
        stalePolls = 0;
        last = {};
    }

    ClusterBusySample update(const uint64_t busy[kMaxLogicalCpus],
                             const uint64_t idle[kMaxLogicalCpus],
                             uint8_t validMask,
                             uint64_t nowMs) {
        uint64_t eSum = 0, pSum = 0, tSum = 0;
        uint32_t eMax = 0, pMax = 0;
        unsigned eCnt = 0, pCnt = 0, tCnt = 0;
        for (unsigned c = 0; c < kMaxLogicalCpus; ++c) {
            const uint8_t bit = uint8_t(1u << c);
            if (!(validMask & bit)) {
                // CPU went offline/unavailable: clear baseline so rejoin rebases cleanly.
                seenMask &= uint8_t(~bit);
                prevBusy[c] = 0;
                prevIdle[c] = 0;
                continue;
            }
            if (!(seenMask & bit)) {
                seenMask |= bit;
                prevBusy[c] = busy[c];
                prevIdle[c] = idle[c];
                continue;
            }
            // Counter rollback (e.g. reset/re-online): rebase immediately instead of pinning stale prev.
            if (busy[c] < prevBusy[c] || idle[c] < prevIdle[c]) {
                prevBusy[c] = busy[c];
                prevIdle[c] = idle[c];
                continue;
            }
            const uint64_t dBusy = busy[c] - prevBusy[c];
            const uint64_t dIdle = idle[c] - prevIdle[c];
            const uint64_t dTotal = dBusy + dIdle;
            if (dTotal < kMinClusterMachWindow) continue;
            prevBusy[c] = busy[c];
            prevIdle[c] = idle[c];
            const uint32_t pct = uint32_t((dBusy * 1000ULL + dTotal / 2ULL) / dTotal);
            tSum += pct;
            ++tCnt;
            if (c < kClusterSplitCpu) {
                eSum += pct;
                if (pct > eMax) eMax = pct;
                ++eCnt;
            } else {
                pSum += pct;
                if (pct > pMax) pMax = pct;
                ++pCnt;
            }
        }
        // If an entire cluster disappeared from validMask, expire into fallback immediately.
        if (!(validMask & 0x0fu) || !(validMask & 0xf0u)) {
            resetSample();
            return last;
        }
        if (eCnt == 0u || pCnt == 0u) {
            if (!hasSample) {
                last = {};
                return last;
            }
            ++stalePolls;
            const bool timeExpired = (nowMs >= lastFreshMs &&
                                      nowMs - lastFreshMs >= kClusterStaleExpireMs);
            if (stalePolls >= kClusterMaxStalePolls || timeExpired) {
                resetSample();
                return last;
            }
            ClusterBusySample cached = last;
            cached.fresh = false;
            return cached;
        }
        const uint32_t rawEAvg = uint32_t((eSum + eCnt / 2u) / eCnt);
        const uint32_t rawPAvg = uint32_t((pSum + pCnt / 2u) / pCnt);
        const uint32_t rawTAvg = uint32_t((tSum + tCnt / 2u) / tCnt);
        auto ewma = [](uint32_t prev, uint32_t cur, bool init) -> uint32_t {
            return init ? (prev + cur + 1u) / 2u : cur;
        };
        last.eAvgPermille     = ewma(last.eAvgPermille, rawEAvg, hasSample);
        last.eMaxCorePermille = ewma(last.eMaxCorePermille, eMax, hasSample);
        last.pAvgPermille     = ewma(last.pAvgPermille, rawPAvg, hasSample);
        last.pMaxCorePermille = ewma(last.pMaxCorePermille, pMax, hasSample);
        last.totalAvgPermille = ewma(last.totalAvgPermille, rawTAvg, hasSample);
        last.valid = true;
        last.fresh = true;
        hasSample = true;
        stalePolls = 0;
        lastFreshMs = nowMs;
        return last;
    }
};

// Class of the latest present when an older frame wins the interval.
enum class FrameTail : uint8_t { None, SubTarget, Target };

struct Sample {
    uint64_t nowMs = 0;
    uint32_t tempDeciC = 0;
    uint32_t inputSeq = 0;
    uint32_t frameDelta = 0;
    uint32_t busyPermille = 0;
    bool panelOff = false;
    bool staticPin = false;
    uint32_t lastFrameCostUs = 0;
    uint32_t lastFlushUs = 0;
    uint32_t lastGapUs = 0;
    uint32_t gpuTempDeciC = 0;
    uint32_t gpuLevel = 0;
    uint32_t observedBigKHz = 0;
    uint32_t requestedBigKHz = 0;
    bool mediaBoost = false;
    uint32_t busyAgeMs = 0; // Age of the last completed CPU tick window.
    uint32_t gpuPeakDeciC = 0; // Highest valid reading since the previous EPSS poll.
    bool splitClusters = false;
    bool splitFresh = false;
    uint32_t eAvgPermille = 0;
    uint32_t eMaxCorePermille = 0;
    uint32_t pAvgPermille = 0;
    uint32_t pMaxCorePermille = 0;
    uint32_t observedLittleKHz = 0;
    FrameTail recoveredTail = FrameTail::None;
};

struct Decision {
    unsigned tier = kQuietGear;
    unsigned mode = 7;
    unsigned thermalCap = kBurstGear;
    bool hot = false;
    bool sensorBad = false;
    bool gpuYield = false;
    bool lmhLimited = false;
    unsigned eTier = kQuietGear;
    unsigned pTier = kQuietGear;
    unsigned lTier = kQuietGear;
    bool pClusterThrottled = false;
};

struct Governor {
    bool fastInteractiveRamp = true;
    bool initialized = false;
    bool hot = false;
    bool wasPanelOff = false;
    bool standbyBoost = false;
    bool gpuYield = false;
    bool lmhLatched = false;
    bool lmhHasPriorHold = false;
    uint32_t lastInputSeq = 0;
    uint32_t calmFrames = 0;
    uint32_t burstSubTargetFrames = 0;
    uint32_t lastGpuTempDeciC = 0;
    uint64_t inputUntilMs = 0;
    uint64_t uiHoldUntilMs = 0;
    uint64_t boostUntilMs = 0;
    uint64_t normalUntilMs = 0;
    uint64_t standbyUntilMs = 0;
    uint64_t lmhHoldUntilMs = 0;
    uint64_t lmhHoldDurationMs = kLmhHoldMs;
    uint64_t pLmhInvertUntilMs = 0;
    uint64_t lastFrameMs = 0;
    uint64_t lastMeasuredFrameMs = 0;
    uint64_t lastDecayMs = 0;
    uint64_t eBoostUntilMs = 0;
    uint64_t eNormalUntilMs = 0;
    uint64_t eLastDecayMs = 0;
    uint32_t pHighStreak = 0;
    uint32_t eHighStreak = 0;
    bool eStandbyBoost = false;
    bool pStandbyBoost = false;
    uint64_t eStandbyUntilMs = 0;
    uint64_t pStandbyUntilMs = 0;
    unsigned thermalCap = kBurstGear;
    unsigned currentTier = kForegroundGear;
    unsigned currentETier = kForegroundGear;
    unsigned currentPTier = kForegroundGear;
    unsigned recoveredBase = kBurstGear; // No outstanding increase from a recovered frame.

    // Compare deadlines modulo the clock width. All policy intervals are
    // shorter than half the range, and zero can be a real wrapped deadline.
    static bool before(uint64_t a, uint64_t b) {
        return a - b > UINT64_MAX / 2u;
    }

    static void extend(uint64_t &deadline, uint64_t target) {
        if (before(deadline, target)) deadline = target;
    }

    static bool isHeavyFrame(uint32_t costUs, uint32_t gapUs) {
        const bool fast = (gapUs > 0u && gapUs <= kFrame120GapMaxUs);
        return costUs >= (fast ? kFrame120TargetUs : kFrame60TargetUs);
    }

    static unsigned targetGear(unsigned previous) {
        if (previous < kNormalGear) return kNormalGear;
        return previous < kBurstGear ? previous + 1u : kBurstGear;
    }

    // Consume edges at their original poll, even when CPU TSENS forces G0.
    // Recovery can use the remaining hold but must not restart an old boost.
    void trackInteraction(const Sample &s) {
        const bool newInput = (s.inputSeq != lastInputSeq);
        lastInputSeq = s.inputSeq;
        if (s.staticPin) return;
        if (s.panelOff) {
            wasPanelOff = true;
            recoveredBase = kBurstGear;
            inputUntilMs = uiHoldUntilMs = boostUntilMs = normalUntilMs = s.nowMs;
            eBoostUntilMs = eNormalUntilMs = s.nowMs;
            calmFrames = burstSubTargetFrames = 0;
            pHighStreak = eHighStreak = 0;
            return;
        }
        if (wasPanelOff) {
            wasPanelOff = false;
            extend(boostUntilMs, s.nowMs + kUnblankBoostHoldMs);
            extend(uiHoldUntilMs, s.nowMs + kUnblankBoostHoldMs);
            extend(normalUntilMs, s.nowMs + kUnblankBoostHoldMs + kNormalCooldownMs);
            calmFrames = burstSubTargetFrames = 0;
        }
        if (newInput) {
            const uint64_t inputHold = fastInteractiveRamp ? kInputBoostHoldMs : kLegacyInputBoostHoldMs;
            extend(inputUntilMs, s.nowMs + inputHold);
            extend(uiHoldUntilMs, s.nowMs + inputHold);
            extend(normalUntilMs, s.nowMs + kNormalCooldownMs);
            calmFrames = 0;
        }
    }

    // A valid peak can only tighten the limit. Release still requires
    // a complete current sample in step(), including after a dropout.
    void observeThermalPeak(uint32_t peak) {
        if (peak >= kThermCap1Enter && thermalCap > kLightGear) thermalCap = kLightGear;
        else if (peak >= kThermCap2Enter && thermalCap > kBalancedGear) thermalCap = kBalancedGear;
        else if (peak >= kThermCap3Enter && thermalCap > kNormalGear) thermalCap = kNormalGear;
        else if (peak >= kThermCap4Enter && thermalCap > kForegroundGear) thermalCap = kForegroundGear;
    }

    Decision step(const Sample &s) {
        if (!initialized) {
            initialized = true;
            lastInputSeq = s.inputSeq;
            lastFrameMs = s.nowMs;
            lastMeasuredFrameMs = s.nowMs;
            lastDecayMs = s.nowMs;
            inputUntilMs = s.nowMs;
            eLastDecayMs = s.nowMs;
            eBoostUntilMs = eNormalUntilMs = pLmhInvertUntilMs = s.nowMs;
            boostUntilMs = s.nowMs + 1500u;
            uiHoldUntilMs = boostUntilMs;
            normalUntilMs = boostUntilMs + kNormalCooldownMs;
        }

        const bool sensorBad = (s.tempDeciC == 0u);
        // Without a paired reading, only a higher peak may change the
        // retained contribution. Level zero withdraws it on DCVS shutdown.
        uint32_t gpuTemp = s.gpuTempDeciC;
        if (!gpuTemp && s.gpuLevel && s.gpuPeakDeciC > lastGpuTempDeciC)
            gpuTemp = s.gpuPeakDeciC;
        if (gpuTemp || !s.gpuLevel) lastGpuTempDeciC = gpuTemp;
        const uint32_t joint = lastGpuTempDeciC > s.tempDeciC ? lastGpuTempDeciC : s.tempDeciC;

        // A peak between polls can cross an entry threshold even if the
        // latest reading has fallen back into the hysteresis band. Release
        // against the latest joint temperature, never a historical peak.
        const uint32_t peak = s.gpuPeakDeciC > joint ? s.gpuPeakDeciC : joint;
        observeThermalPeak(peak);
        if (!sensorBad) {
            if (thermalCap == kLightGear && joint <= kThermCap1Exit) thermalCap = kBalancedGear;
            if (thermalCap == kBalancedGear && joint <= kThermCap2Exit) thermalCap = kNormalGear;
            if (thermalCap == kNormalGear && joint <= kThermCap3Exit) thermalCap = kForegroundGear;
            if (thermalCap == kForegroundGear && joint <= kThermCap4Exit) thermalCap = kBurstGear;
            hot = (thermalCap <= kLightGear);
        } else {
            hot = false;
        }

        // A fresh GPU peak can arm yield even while CPU TSENS forces G0.
        if (s.gpuLevel >= kGpuYieldLevel && gpuTemp >= kGpuYieldTempEnter &&
            s.lastFlushUs < kGpuYieldFlushMaxUs) {
            gpuYield = true;
        }

        trackInteraction(s);
        if (sensorBad) {
            currentTier = currentETier = currentPTier = kQuietGear;
            calmFrames = 0;
            burstSubTargetFrames = 0;
            pHighStreak = eHighStreak = 0;
            standbyBoost = eStandbyBoost = pStandbyBoost = false;
            standbyUntilMs = eStandbyUntilMs = pStandbyUntilMs = 0;
            // A missing CPU reading cannot release GPU yield or cancel LMh
            // backoff. Recheck their exit conditions on the next valid poll.
            return {kQuietGear, 7u, kQuietGear, false, true, false, false,
                    kQuietGear, kQuietGear, kQuietGear, false};
        }

        if (s.gpuLevel < kGpuYieldLevel || lastGpuTempDeciC <= kGpuYieldTempExit ||
            s.lastFlushUs >= kGpuYieldFlushRelease) {
            gpuYield = false;
        }

        // Hardware LMh anti-windup: latch the G4 cap for a bounded hold with
        // exponential backoff (1 s -> 2 s -> 4 s) before probing G5 again,
        // preventing 5 <-> 4 oscillation when hardware throttle persists.
        const bool lmhGap = (s.observedBigKHz > 0u &&
                             s.requestedBigKHz > s.observedBigKHz + kLmhGapKHz);
        if (lmhGap) {
            if (!lmhLatched) {
                if (lmhHasPriorHold && !before(lmhHoldUntilMs + kLmhProbeWindowMs, s.nowMs)) {
                    const uint64_t next = lmhHoldDurationMs * 2u;
                    lmhHoldDurationMs = next > kLmhMaxHoldMs ? kLmhMaxHoldMs : next;
                } else {
                    lmhHoldDurationMs = kLmhHoldMs;
                }
                lmhLatched = true;
                lmhHasPriorHold = true;
            }
            lmhHoldUntilMs = s.nowMs + lmhHoldDurationMs;
        } else if (lmhLatched && !before(s.nowMs, lmhHoldUntilMs)) {
            lmhLatched = false;
        } else if (!lmhLatched && lmhHasPriorHold && before(lmhHoldUntilMs + kLmhProbeWindowMs, s.nowMs)) {
            lmhHasPriorHold = false;
            lmhHoldUntilMs = 0;
            lmhHoldDurationMs = kLmhHoldMs;
        }
        const bool lmhLimited = lmhGap || lmhLatched;

        // Pause Edge Stir-the-Pot swaps onto P when severe thermal throttling
        // caps both clusters to Gear 1 or active LMh pulls observed P below E.
        if (lmhGap && s.observedLittleKHz > 0u && s.observedBigKHz < s.observedLittleKHz) {
            pLmhInvertUntilMs = s.nowMs + kLmhHoldMs;
        } else if (s.observedBigKHz > 0u && s.observedLittleKHz > 0u &&
                   s.observedBigKHz >= s.observedLittleKHz + kLmhGapKHz) {
            pLmhInvertUntilMs = s.nowMs;
        }
        const bool pLmhInverted = lmhLimited && before(s.nowMs, pLmhInvertUntilMs);
        const bool pThrottled = (!s.panelOff) && (thermalCap <= kLightGear || pLmhInverted);

        unsigned eEffCap = thermalCap;
        if (gpuYield && eEffCap > kNormalGear) eEffCap = kNormalGear;
        unsigned effCap = eEffCap;
        if (lmhLimited && effCap > kForegroundGear) effCap = kForegroundGear;

        if (s.staticPin) {
            const unsigned want = kForegroundGear < thermalCap ? kForegroundGear : thermalCap;
            currentTier = currentETier = currentPTier = want;
            return {want, hot ? 4u : 3u, thermalCap, hot, false, false, lmhLimited,
                    want, want, want, pThrottled};
        }

        // Reusing an estimate must not restart its hold on every poll.
        const uint64_t busyAt = s.nowMs - s.busyAgeMs;
        if (s.panelOff) {
            lmhLatched = false;
            lmhHasPriorHold = false;
            lmhHoldUntilMs = 0;
            lmhHoldDurationMs = kLmhHoldMs;
            pLmhInvertUntilMs = s.nowMs;
            if (s.splitClusters) {
                // CpuLoad is rebased on fallback. Retire its old standby
                // vote too, even if its original hold has not expired.
                standbyBoost = false;
                standbyUntilMs = 0;
                if (s.splitFresh) {
                    if (s.eAvgPermille >= kStandbyBusyPermille || s.eMaxCorePermille >= kEMaxNormalPermille) {
                        eStandbyBoost = true;
                        eStandbyUntilMs = s.nowMs + kStandbyHoldMs;
                    } else if (eStandbyBoost && s.eAvgPermille < kStandbyExitPermille && !before(s.nowMs, eStandbyUntilMs)) {
                        eStandbyBoost = false;
                    }
                    if (s.pAvgPermille >= kStandbyBusyPermille || s.pMaxCorePermille >= kPMaxFgPermille) {
                        pStandbyBoost = true;
                        pStandbyUntilMs = s.nowMs + kStandbyHoldMs;
                    } else if (pStandbyBoost && s.pAvgPermille < kStandbyExitPermille && !before(s.nowMs, pStandbyUntilMs)) {
                        pStandbyBoost = false;
                    }
                } else {
                    if (eStandbyBoost && !before(s.nowMs, eStandbyUntilMs)) eStandbyBoost = false;
                    if (pStandbyBoost && !before(s.nowMs, pStandbyUntilMs)) pStandbyBoost = false;
                }
                unsigned eWant = eStandbyBoost ? kNormalGear : kQuietGear;
                unsigned pWant = pStandbyBoost ? kNormalGear : kQuietGear;
                if (eWant > eEffCap) eWant = eEffCap;
                if (pWant > effCap) pWant = effCap;
                const unsigned lWant = eWant > pWant ? eWant : pWant;
                currentETier = eWant;
                currentPTier = pWant;
                currentTier = lWant;
                return {lWant, hot ? 4u : (lWant ? 2u : 1u), thermalCap, hot, false, gpuYield, lmhLimited,
                        eWant, pWant, lWant, false};
            }
            // The split sampling window has been lost. A later rejoin
            // must cross the entry threshold again to request G3.
            eStandbyBoost = pStandbyBoost = false;
            eStandbyUntilMs = pStandbyUntilMs = 0;
            if (s.busyPermille >= kStandbyBusyPermille) {
                standbyBoost = true;
                standbyUntilMs = busyAt + kStandbyHoldMs;
            } else if (standbyBoost && s.busyPermille < kStandbyExitPermille && !before(s.nowMs, standbyUntilMs)) {
                standbyBoost = false;
            }
            unsigned want = standbyBoost ? kNormalGear : kQuietGear;
            if (want > effCap) want = effCap;
            currentTier = currentETier = currentPTier = want;
            return {want, hot ? 4u : (want ? 2u : 1u), thermalCap, hot, false, gpuYield, lmhLimited,
                    want, want, want, false};
        }
        standbyBoost = eStandbyBoost = pStandbyBoost = false;
        standbyUntilMs = eStandbyUntilMs = pStandbyUntilMs = 0;

        // Input and media hold G4. Preserve the sub-target streak so repeated
        // hints cannot keep G5 pinned after the burst that requested it ends.
        if (s.mediaBoost) {
            extend(boostUntilMs, s.nowMs + 180u);
            extend(uiHoldUntilMs, s.nowMs + 180u);
            extend(normalUntilMs, s.nowMs + kNormalCooldownMs);
            calmFrames = 0;
        }

        unsigned frameWant = 0u;
        bool calmStepDown = false;
        bool burstRelease = false;
        const unsigned prevPTier = s.splitClusters ? currentPTier : currentTier;
        // Thermal clamps and missing TSENS can temporarily park the CPU
        // below the base. The existing hold can still lift it on recovery.
        if (recoveredBase < kBurstGear && prevPTier <= recoveredBase &&
            !before(s.nowMs, normalUntilMs)) recoveredBase = kBurstGear;
        if (s.frameDelta > 0u) {
            const bool afterIdle = s.nowMs - lastFrameMs >= kQuietFrameIdleMs;
            lastFrameMs = s.nowMs;
            extend(uiHoldUntilMs, s.nowMs + kQuietFrameIdleMs);
            const bool is120 = (s.lastGapUs > 0u && s.lastGapUs <= kFrame120GapMaxUs);
            const uint32_t targetUs = is120 ? kFrame120TargetUs : kFrame60TargetUs;
            const uint32_t overUs   = is120 ? kFrame120OverUs   : kFrame60OverUs;
            if (s.lastFrameCostUs > 0u) {
                lastMeasuredFrameMs = s.nowMs;
                // An isolated recovered peak must not pin the extra tiers
                // throughout a stream between 60% and 100% of the budget.
                // Preserve the tier that the latest frame itself requested.
                if (s.lastFrameCostUs >= targetUs) {
                    if (s.recoveredTail == FrameTail::None) recoveredBase = kBurstGear;
                    else if (s.recoveredTail == FrameTail::Target) recoveredBase = targetGear(prevPTier);
                    else if (prevPTier < recoveredBase)
                        recoveredBase = prevPTier > kLightGear ? prevPTier : kLightGear;
                }
                if (s.lastFrameCostUs >= overUs) {
                    // A single missed deadline can jump P to G5. When the
                    // clusters are coupled, retain the two-step ramp so a
                    // cold frame does not send both clusters to maximum.
                    if (fastInteractiveRamp && s.splitClusters) {
                        frameWant = kBurstGear;
                    } else {
                        frameWant = prevPTier + 2u > kBurstGear ? kBurstGear : prevPTier + 2u;
                        if (frameWant < kForegroundGear) frameWant = kForegroundGear;
                    }
                    extend(boostUntilMs, s.nowMs + kFrameBoostHoldMs);
                    extend(uiHoldUntilMs, s.nowMs + kFrameBoostHoldMs);
                    extend(normalUntilMs, s.nowMs + kFrameBoostHoldMs + kNormalCooldownMs);
                    calmFrames = 0;
                    burstSubTargetFrames = 0;
                } else if (s.lastFrameCostUs >= targetUs) {
                    frameWant = targetGear(prevPTier);
                    extend(normalUntilMs, s.nowMs + 600u);
                    calmFrames = 0;
                    burstSubTargetFrames = 0;
                } else {
                    if (prevPTier == kBurstGear) {
                        if (++burstSubTargetFrames >= kBurstReleaseFrames) {
                            burstSubTargetFrames = 0;
                            burstRelease = true;
                        }
                    } else {
                        burstSubTargetFrames = 0;
                    }
                    if (prevPTier > recoveredBase || s.lastFrameCostUs < (targetUs * 60u) / 100u) {
                        if (++calmFrames >= kCalmFrameCount) {
                            calmFrames = 0;
                            calmStepDown = true;
                        }
                    } else {
                        calmFrames = 0;
                    }
                }
            } else {
                // Unmeasured swap tick (cost==0, e.g. legacy swaps without fresh
                // frameCount): do NOT refresh lastMeasuredFrameMs so bounded decay
                // still steps down from burst/high gears once demand subsides.
                // A 20 ms poll can see three legacy swaps at 120 Hz. Only
                // use that count to bootstrap a new stream after idle. In a
                // steady stream it says nothing about missed deadlines and
                // must not erase the last measured sub-target streak.
                if (afterIdle && s.frameDelta >= 3u) {
                    frameWant = kForegroundGear;
                    extend(boostUntilMs, s.nowMs + kFrameBoostHoldMs);
                    extend(uiHoldUntilMs, s.nowMs + kFrameBoostHoldMs);
                    extend(normalUntilMs, s.nowMs + kFrameBoostHoldMs + kNormalCooldownMs);
                    calmFrames = 0;
                    burstSubTargetFrames = 0;
                }
            }
        }

        if (s.splitClusters) {
            // Decoupled per-cluster DVFS:
            //   - Interactive single-tick ramp (gk-epss-fast=1): during input/frame/UI
            //     activity, P-cluster jumps to G5 on the first fresh tick once a single P
            //     core hits >=620 permille OR cross-core cluster work hits >=240 permille
            //     (~0.96 core, preventing migration dilution across cpu4..7).
            //   - Non-interactive compute keeps the 2-tick >=880 permille burst streak so
            //     idle/background power is unchanged.
            //   - Background E-cluster saturation lifts E to G3/G4 while idle P stays at G0.
            //   - Cached/sub-window reads (splitFresh == false) NEVER advance burst streaks or
            //     extend hold timers; existing floors hold until either fresh data arrives or the
            //     sampler expires into HOST_CPU_LOAD_INFO fallback.
            const bool inputActive = before(s.nowMs, inputUntilMs);
            const bool interactive = inputActive || before(s.nowMs, uiHoldUntilMs) || s.frameDelta > 0u;
            unsigned pBusyWant = kQuietGear;
            if (s.splitFresh) {
                if (s.pMaxCorePermille >= kPMaxBurstPermille) {
                    ++pHighStreak;
                } else {
                    pHighStreak = 0;
                }
                const bool fastInteractiveBurst = fastInteractiveRamp && interactive &&
                    (s.pMaxCorePermille >= kPMaxInteractiveBurstPermille ||
                     s.pAvgPermille >= kPAvgInteractiveBurstPermille);
                if (s.pAvgPermille >= kPAvgBurstPermille || pHighStreak >= kSingleCoreBurstTicks ||
                    fastInteractiveBurst) {
                    pBusyWant = kBurstGear;
                    extend(boostUntilMs, s.nowMs + kLoadBoostHoldMs);
                    extend(normalUntilMs, s.nowMs + kLoadBoostHoldMs + kNormalCooldownMs);
                    calmFrames = 0;
                    burstSubTargetFrames = 0;
                } else if (s.pMaxCorePermille >= kPMaxFgPermille || s.pAvgPermille >= kPAvgFgPermille) {
                    pBusyWant = kForegroundGear;
                    extend(boostUntilMs, s.nowMs + kLoadBoostHoldMs);
                    extend(normalUntilMs, s.nowMs + kLoadBoostHoldMs + kNormalCooldownMs);
                    calmFrames = 0;
                } else if (s.pMaxCorePermille >= kPMaxNormalPermille || s.pAvgPermille >= kPAvgNormalPermille) {
                    pBusyWant = kNormalGear;
                } else if (s.pMaxCorePermille >= kPMaxBalPermille || s.pAvgPermille >= kPAvgBalPermille) {
                    pBusyWant = kBalancedGear;
                }
            }

            unsigned pFloor = kQuietGear;
            if (inputActive || before(s.nowMs, boostUntilMs)) pFloor = kForegroundGear;
            else if (before(s.nowMs, normalUntilMs)) pFloor = kNormalGear;
            else if (s.frameDelta > 0u) pFloor = kLightGear;

            // Interactive floor (input/frames/media) excluding pure single-core compute.
            const bool uiActive = (inputActive || frameWant >= kForegroundGear || s.mediaBoost);

            unsigned pWant = pFloor;
            if (frameWant > pWant) pWant = frameWant;
            if (pBusyWant > pWant) pWant = pBusyWant;

            if (pWant < currentPTier) {
                const bool quietFrames = (s.nowMs - lastFrameMs >= kQuietFrameIdleMs);
                const bool unmeasuredFrames = (s.nowMs - lastMeasuredFrameMs >= kQuietFrameIdleMs);
                if (calmStepDown) {
                    const unsigned stepped = currentPTier > kLightGear ? currentPTier - 1u : kLightGear;
                    pWant = stepped > pWant ? stepped : pWant;
                    lastDecayMs = s.nowMs;
                } else if (burstRelease && currentPTier == kBurstGear) {
                    pWant = kForegroundGear > pWant ? kForegroundGear : pWant;
                    lastDecayMs = s.nowMs;
                } else if (quietFrames && s.nowMs - lastDecayMs >= kQuietStepDecayMs) {
                    pWant = currentPTier - 1u;
                    lastDecayMs = s.nowMs;
                } else if (unmeasuredFrames && s.nowMs - lastDecayMs >= kUnmeasuredStepDecayMs) {
                    pWant = currentPTier - 1u;
                    lastDecayMs = s.nowMs;
                } else {
                    pWant = currentPTier;
                }
            } else {
                lastDecayMs = s.nowMs;
            }
            if (pWant > effCap) pWant = effCap;

            unsigned eBusyWant = kQuietGear;
            if (s.splitFresh) {
                if (s.eMaxCorePermille >= kEMaxFgPermille) {
                    ++eHighStreak;
                } else {
                    eHighStreak = 0;
                }
                if (s.eAvgPermille >= kEAvgFgPermille || eHighStreak >= kSingleCoreBurstTicks) {
                    eBusyWant = kForegroundGear;
                    extend(eBoostUntilMs, s.nowMs + kLoadBoostHoldMs);
                    extend(eNormalUntilMs, s.nowMs + kLoadBoostHoldMs + kNormalCooldownMs);
                } else if (s.eAvgPermille >= kEAvgNormalPermille || s.eMaxCorePermille >= kEMaxNormalPermille) {
                    eBusyWant = kNormalGear;
                    extend(eNormalUntilMs, s.nowMs + kLoadBoostHoldMs);
                } else if (s.eAvgPermille >= kEAvgBalPermille || s.eMaxCorePermille >= kEMaxBalPermille) {
                    eBusyWant = kBalancedGear;
                } else if (s.eAvgPermille >= kEAvgLightPermille) {
                    eBusyWant = kLightGear;
                }
            }

            unsigned eFloor = kQuietGear;
            if (before(s.nowMs, eBoostUntilMs)) eFloor = kForegroundGear;
            else if (before(s.nowMs, eNormalUntilMs)) eFloor = kNormalGear;
            else if (uiActive) eFloor = kBalancedGear;

            unsigned eWant = eFloor > eBusyWant ? eFloor : eBusyWant;
            if (eWant < currentETier) {
                if (s.nowMs - eLastDecayMs >= kQuietStepDecayMs) {
                    eWant = currentETier - 1u;
                    eLastDecayMs = s.nowMs;
                } else {
                    eWant = currentETier;
                }
            } else {
                eLastDecayMs = s.nowMs;
            }
            if (eWant > eEffCap) eWant = eEffCap;

            const unsigned lWant = eWant > pWant ? eWant : pWant;
            currentETier = eWant;
            currentPTier = pWant;
            currentTier = lWant;
            const unsigned outMode = hot ? 4u : (lWant >= kForegroundGear ? 3u : (lWant >= kBalancedGear ? 2u : 1u));
            return {lWant, outMode, thermalCap, hot, false, gpuYield, lmhLimited,
                    eWant, pWant, lWant, pThrottled};
        }

        // Fallback or gkfq-split=0: clear split burst streaks so stale streaks cannot leak across modes.
        pHighStreak = 0;
        eHighStreak = 0;

        // Legacy coupled 8-core CPU busy demand with Schmitt hysteresis (gkfq-split=0).
        unsigned busyWant = kQuietGear;
        if (s.busyPermille >= kBoostEnterPermille) {
            busyWant = s.busyPermille >= kBurstEnterPermille ? kBurstGear : kForegroundGear;
            extend(boostUntilMs, busyAt + kLoadBoostHoldMs);
            extend(normalUntilMs, busyAt + kLoadBoostHoldMs + kNormalCooldownMs);
            calmFrames = 0;
            // G4 demand must still allow sub-target frames to release G5.
            if (busyWant == kBurstGear) burstSubTargetFrames = 0;
        } else if (s.busyPermille >= (currentTier >= kNormalGear ? kNormalExitPermille : kNormalEnterPermille)) {
            busyWant = kNormalGear;
        }

        unsigned floorWant = kQuietGear;
        if (before(s.nowMs, inputUntilMs) || before(s.nowMs, boostUntilMs)) floorWant = kForegroundGear;
        else if (before(s.nowMs, normalUntilMs)) floorWant = kNormalGear;
        else if (s.frameDelta > 0u) floorWant = kLightGear;

        unsigned want = floorWant;
        if (frameWant > want) want = frameWant;
        if (busyWant > want) want = busyWant;

        if (want < currentTier) {
            const bool quietFrames = (s.nowMs - lastFrameMs >= kQuietFrameIdleMs);
            const bool unmeasuredFrames = (s.nowMs - lastMeasuredFrameMs >= kQuietFrameIdleMs);
            if (calmStepDown) {
                const unsigned stepped = currentTier > kLightGear ? currentTier - 1u : kLightGear;
                want = stepped > want ? stepped : want;
                lastDecayMs = s.nowMs;
            } else if (burstRelease && currentTier == kBurstGear) {
                want = kForegroundGear > want ? kForegroundGear : want;
                lastDecayMs = s.nowMs;
            } else if (quietFrames && s.nowMs - lastDecayMs >= kQuietStepDecayMs) {
                want = currentTier - 1u;
                lastDecayMs = s.nowMs;
            } else if (unmeasuredFrames && s.nowMs - lastDecayMs >= kUnmeasuredStepDecayMs) {
                want = currentTier - 1u;
                lastDecayMs = s.nowMs;
            } else {
                want = currentTier;
            }
        } else {
            lastDecayMs = s.nowMs;
        }

        if (want > effCap) want = effCap;
        currentTier = currentETier = currentPTier = want;
        const unsigned outMode = hot ? 4u : (want >= kForegroundGear ? 3u : (want >= kBalancedGear ? 2u : 1u));
        return {want, outMode, thermalCap, hot, false, gpuYield, lmhLimited,
                want, want, want, pThrottled};
    }

    unsigned pollIntervalMs(bool staticPin, bool panelOff) const {
        if (staticPin) return 100u;
        if (panelOff || currentTier == kQuietGear) return 50u;
        return 20u;
    }

    bool allowEarlyWake(bool staticPin, bool panelOff) const {
        // A latched G1 cap still leaves headroom at idle. Recheck both
        // sensors on the first touch instead of waiting for the G0 timer.
        // At a hot G1 the normal poll still handles subsequent reports.
        return !staticPin && (panelOff || currentPTier == kQuietGear ||
                             (!hot && currentPTier < kForegroundGear));
    }
    bool allowEarlyInputWake(bool staticPin, bool panelOff) const {
        return allowEarlyWake(staticPin, panelOff);
    }
};

} // namespace gkepss
