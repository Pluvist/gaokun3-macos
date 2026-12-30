// SPDX-License-Identifier: BSD-2-Clause-Patent
// clang++ -std=c++17 -O1 -fsanitize=address,undefined tests/ecocpu_host.cpp
#include "../board/gaokun3/native/GaokunEpssPolicy.h"
#include <cstdio>

using namespace gkepss;

static unsigned failures;
#define CHECK(expr) do { if (!(expr)) { \
    std::printf("FAIL line %d: %s\n", __LINE__, #expr); ++failures; \
} } while (0)

// Timing and legacy swaps are separate streams. A 20 ms worker poll sees
// only the latest timed frame and cannot count every swap as a calm frame.
static void scroll(unsigned hz) {
    Governor g{};
    Sample s{1000, 480};
    const unsigned target = hz == 120 ? kFrame120TargetUs : kFrame60TargetUs;
    const unsigned over = hz == 120 ? kFrame120OverUs : kFrame60OverUs;
    const unsigned loads[] = {279, 190, 189, 125, 95, 94, 70};
    unsigned burstPolls = 0, belowTarget = 0;
    for (unsigned i = 0; i < 500; ++i) {
        const unsigned prev = i * 20, now = prev + 20;
        const unsigned frames = now * hz / 1000 - prev * hz / 1000;
        s.frameDelta = frames + now * 120 / 1000 - prev * 120 / 1000;
        s.lastGapUs = frames ? 1000000 / hz : 0;
        s.lastFrameCostUs = frames ? target - 1 : 0;
        s.busyPermille = loads[i % (sizeof(loads) / sizeof(loads[0]))];
        s.nowMs += 20;
        ++s.inputSeq;
        // Force a real burst every second, then interrupt the sub-target
        // streak with a timed miss and another poll of genuine CPU demand.
        const unsigned phase = i % 50;
        if (phase == 0 || phase == 4) s.busyPermille = kBurstEnterPermille;
        if (phase == 3 && frames) s.lastFrameCostUs = over;
        if (phase == 49) s.lastFrameCostUs = target;
        if (s.busyPermille >= kBurstEnterPermille || s.lastFrameCostUs >= target)
            belowTarget = 0;
        else if (frames)
            ++belowTarget;
        const auto d = g.step(s);
        if (d.tier == kBurstGear) ++burstPolls;
        CHECK(d.tier == (belowTarget < kBurstReleaseFrames ? kBurstGear : kForegroundGear));
    }
    std::printf("%u Hz + 120 Hz swaps: %u/500 burst polls\n", hz, burstPolls);
}

static void gpuDropout() {
    Governor g{};
    Sample s{1000, 480, 0, 0, kBurstEnterPermille};
    auto poll = [&](unsigned level, unsigned gpu, unsigned flush = 0) {
        s.nowMs += 20;
        s.gpuLevel = level;
        s.gpuTempDeciC = gpu;
        s.frameDelta = flush ? 1 : 0;
        s.lastFrameCostUs = s.lastFlushUs = flush;
        return g.step(s);
    };
    CHECK(poll(5, kGpuYieldTempEnter).gpuYield);
    CHECK(poll(5, 0).tier == kNormalGear);
    CHECK(poll(5, kGpuYieldTempExit + 1).gpuYield);
    CHECK(poll(5, 0, kGpuYieldFlushRelease).tier == kBurstGear);
    CHECK(poll(5, 0).tier == kBurstGear); // never enter yield on stale heat
    CHECK(poll(5, kGpuYieldTempEnter).gpuYield);
    CHECK(poll(1, 0).tier == kBurstGear); // GPU no longer heavy
    CHECK(poll(1, kThermCap3Enter).tier == kNormalGear);
    s.tempDeciC = kThermCap1Enter;
    CHECK(poll(1, 0).tier == kLightGear);
    s.tempDeciC = 480;
    CHECK(poll(1, 0).tier == kNormalGear); // CPU cooled, GPU still unknown
    CHECK(poll(0, 0).tier == kBurstGear); // DCVS stopped
    CHECK(poll(1, 0).tier == kBurstGear);
}

static void thermal() {
    struct Limit { unsigned enter, exit, cap; };
    const Limit limits[] = {
        {kThermCap4Enter, kThermCap4Exit, kForegroundGear},
        {kThermCap3Enter, kThermCap3Exit, kNormalGear},
        {kThermCap2Enter, kThermCap2Exit, kBalancedGear},
        {kThermCap1Enter, kThermCap1Exit, kLightGear},
    };
    for (auto limit : limits) {
        Governor g{};
        Sample s{1000, 480, 0, 0, kBurstEnterPermille};
        s.gpuLevel = 1;
        auto poll = [&](unsigned cpu, unsigned gpu) {
            s.nowMs += g.pollIntervalMs(false, false);
            s.tempDeciC = cpu;
            s.gpuTempDeciC = gpu;
            return g.step(s);
        };
        CHECK(poll(480, limit.enter).tier == limit.cap);
        unsigned escapes = 0;
        // DCVS stays running. One invalid GPU sample followed by readings
        // inside the hysteresis band must not undo the entire thermal hold.
        for (unsigned i = 0; i < 100; ++i) {
            auto d = poll(480, i ? limit.exit + 1 : 0);
            escapes += d.tier > limit.cap;
        }
        std::printf("GPU %u dC: %u/100 polls above cap G%u\n", limit.enter, escapes, limit.cap);
        CHECK(!escapes);
        CHECK(poll(480, limit.exit).tier == limit.cap + 1);
        CHECK(poll(480, 480).tier == kBurstGear);
        CHECK(poll(limit.enter, 480).tier == limit.cap);
        CHECK(poll(0, 480).sensorBad);
        CHECK(poll(limit.exit + 1, 480).tier == limit.cap);
        CHECK(poll(limit.exit, 480).tier == limit.cap + 1);
        CHECK(poll(480, 480).tier == kBurstGear);
        // The GPU can still cross an entry threshold during CPU TSENS loss.
        CHECK(poll(0, limit.enter).tier == kQuietGear);
        CHECK(poll(480, limit.exit + 1).tier == limit.cap);
        CHECK(poll(480, 480).tier == kBurstGear);
    }
}

static void standby() {
    Governor g{};
    Sample s{1000, 430};
    auto poll = [&](unsigned ms, bool off, unsigned cpu, unsigned busy = 70) {
        s.nowMs += ms;
        s.panelOff = off;
        s.tempDeciC = cpu;
        s.busyPermille = busy;
        return g.step(s);
    };
    g.step(s);
    for (unsigned i = 0; i < 6; ++i) poll(1000, false, 430);
    CHECK(g.currentTier == kQuietGear);
    CHECK(poll(50, true, 0).sensorBad);
    CHECK(poll(50, false, 430).tier == kForegroundGear);
    CHECK(poll(50, true, 430, kStandbyBusyPermille - 1).tier == kQuietGear);
    CHECK(poll(50, true, 430, kStandbyBusyPermille).tier == kNormalGear);
    CHECK(poll(kStandbyHoldMs - 1, true, 430).tier == kNormalGear);
    CHECK(poll(1, true, 430, kStandbyExitPermille).tier == kNormalGear);
    CHECK(poll(50, true, 430, kStandbyExitPermille - 1).tier == kQuietGear);
    CHECK(poll(50, false, 0).sensorBad);
    // Unblank occurred during the outage. Don't restart its boost much later.
    CHECK(poll(kUnblankBoostHoldMs + kNormalCooldownMs, false, 430).tier == kQuietGear);
    CHECK(poll(50, true, 430).tier == kQuietGear);
    CHECK(poll(50, false, 430).tier == kForegroundGear);
    for (unsigned i = 0; i < 6; ++i) poll(1000, false, 430);
    CHECK(g.currentTier == kQuietGear);
    ++s.inputSeq;
    CHECK(poll(50, false, 0).sensorBad);
    CHECK(poll(50, false, 430).tier == kForegroundGear);
}

// Shift every poll of the same trace to clock zero in turn. A timer that
// straddles UINT64_MAX must behave exactly like its non-wrapping counterpart.
static void clockWrap() {
    unsigned mismatches = 0, clampErrors = 0;
    for (unsigned wrapAt = 0; wrapAt <= 14000; wrapAt += 20) {
        Governor reference{}, shifted{};
        Sample s{0, 480, UINT32_MAX};
        for (unsigned t = 0; t <= 14000; t += 20) {
            s.nowMs = t;
            if (t == 3200 || t == 3260) ++s.inputSeq; // includes sequence wrap
            s.frameDelta = t >= 3260 && t < 4500 ? 2 : 0;
            s.lastGapUs = s.frameDelta ? 8333 : 0;
            s.lastFrameCostUs = !s.frameDelta ? 0 : t == 3260 ? kFrame120OverUs : 1000;
            s.mediaBoost = t == 4800;
            s.panelOff = t >= 5200 && t < 6000;
            s.busyPermille = t == 5200 ? kStandbyBusyPermille :
                             t >= 6600 && t < 10400 ? kBurstEnterPermille : 70;
            s.tempDeciC = t >= 7000 && t < 7100 ? kThermCap1Enter : 480;
            s.requestedBigKHz = 2688000;
            s.observedBigKHz = t == 6600 || t == 7800 ? 2400000 : s.requestedBigKHz;
            const auto a = reference.step(s);
            s.nowMs -= wrapAt;
            const auto b = shifted.step(s);
            mismatches += a.tier != b.tier || a.thermalCap != b.thermalCap || a.mode != b.mode;
            clampErrors += a.lmhLimited != b.lmhLimited;
            if (!wrapAt) {
                if (t == 3200 || t == 6000) CHECK(a.tier == kForegroundGear);
                if (t == 3260 || t == 7600 || t == 9800) CHECK(a.tier == kBurstGear);
                if (t == 7000) CHECK(a.hot && a.tier == kLightGear);
                if (t == 9780) CHECK(a.lmhLimited && a.tier == kForegroundGear);
                if (t == 14000) CHECK(a.tier == kQuietGear);
            }
        }
    }
    std::printf("Clock wrap: %u mismatched votes, %u LMh mismatches\n", mismatches, clampErrors);
    CHECK(!mismatches && !clampErrors);
}

int main() {
    scroll(10);
    scroll(25);
    scroll(30);
    scroll(60);
    scroll(120);
    thermal();
    gpuDropout();
    standby();
    clockWrap();
    return failures ? 1 : 0;
}
