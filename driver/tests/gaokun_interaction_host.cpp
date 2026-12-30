// SPDX-License-Identifier: BSD-2-Clause-Patent
// clang++ -std=c++17 tests/gaokun_interaction_host.cpp
// For the old boolean event API, compile stdin with -DGK3_BOOL_EVENTS -I<ref>/tests.
#include "../board/gaokun3/native/GaokunEpssPolicy.h"
#include "../gpu/native/GaokunDcvs.h"
#include <cassert>
#include <cstdio>

namespace dcvs = gaokun::dcvs;

struct Work {
    unsigned costUs = 0, cpuPermille = 70, gpuPct = 0;
    bool drag = false;
    unsigned cpuTemp = 480, gpuTemp = 450;
    bool ripple = false;
};

struct Counts {
    unsigned frames = 0, burst = 0, cpuChanges = 0, gpuChanges = 0;
};

// Periodic polls only, assuming successful votes. Coalesce presents and
// submits independently. EPSS sees the latest published M9 level and peak.
struct Replay {
    unsigned hz, swapsHz = 0;
    gkepss::Governor cpu{};
    gkepss::Sample s{};
    dcvs::Policy gpu{};
    dcvs::ReadingWindow window{{{}, 1}, {}};
    unsigned ms = 0, nextCpu = 1, nextGpu = 51, level = dcvs::floorLevel;
    uint64_t submit = 0, input = 0, lastPresent = 0;

    Counts run(unsigned durationMs, Work w = {}) {
        Counts n{};
        unsigned polls = 0;
        const unsigned end = ms + durationMs;
        while (ms < end) {
            ++ms;
            // Absolute frame times retain the fractional 60/120 Hz period
            // across polls, idle gaps and changes of workload.
            auto tick = [&](unsigned rate) -> uint64_t {
                const uint64_t frame = uint64_t(ms)*rate/1000;
                return frame == uint64_t(ms-1)*rate/1000 ? 0 : frame*1000000/rate;
            };
            const auto present = w.costUs ? tick(hz) : 0;
            if (present) {
                ++n.frames;
                ++s.frameDelta;
                s.lastGapUs = lastPresent ? unsigned(present - lastPresent) : 0;
                lastPresent = present;
                s.lastFrameCostUs = w.costUs;
                s.lastFlushUs = w.costUs / 8; // cheap flush, copy dominates at both rates
                if (w.drag) {
                    ++s.inputSeq;
                    input = present;
                }
            }
            const auto swap = swapsHz && w.costUs ? tick(swapsHz) : present;
            if (swap) {
                if (swapsHz) ++s.frameDelta;
                submit = swap;
            }
            if (ms == nextGpu) {
                // Supply measured busy percentages, but age the real CP
                // reference window across delayed polls.
                const uint64_t now = ms * 1000ULL;
                const bool valid = window.reference(now, true) != nullptr;
                window.record({{}, now}, true);
                const unsigned peak = w.gpuTemp - (w.ripple && (polls++ & 1));
                const auto d = gpu.step(level, now,
#ifdef GK3_BOOL_EVENTS
                    submit || input, w.gpuPct, 255, peak, valid, input != 0);
#else
                    {submit, input}, w.gpuPct, 255, peak, valid);
#endif
                submit = input = 0;
                n.gpuChanges += level != d.level;
                level = d.level;
                assert(level >= dcvs::floorLevel && level <= 6);
                if (!valid || peak >= dcvs::hot) assert(level == dcvs::floorLevel);
                if (peak >= dcvs::warmMid) assert(level <= 3);
                if (peak >= dcvs::warm) assert(level <= 4);
                s.gpuLevel = level;
                s.gpuTempDeciC = peak;
                nextGpu += dcvs::pollIntervalMs(true, level, 0);
            }
            if (ms == nextCpu) {
                s.nowMs = ms;
                s.busyPermille = w.cpuPermille;
                s.tempDeciC = w.cpuTemp;
                const unsigned prior = cpu.currentTier;
                const auto d = cpu.step(s);
                assert(d.tier <= d.thermalCap);
                if (d.gpuYield) assert(d.tier <= gkepss::kNormalGear);
                n.cpuChanges += d.tier != prior;
                n.burst += d.tier == gkepss::kBurstGear;
                s.frameDelta = s.lastFrameCostUs = s.lastFlushUs = s.lastGapUs = 0;
                nextCpu += cpu.pollIntervalMs(false, false);
            }
        }
        return n;
    }
};

static unsigned failures;
#define CHECK(expr) do { if (!(expr)) { \
    std::printf("FAIL %u Hz at %u ms G%u/L%u: %s\n", r.hz, r.ms, r.cpu.currentTier, r.level, #expr); \
    ++failures; } } while (0)

static void interaction(unsigned hz) {
    Replay r{hz};
    const Work heavy{920000/hz, 160, 85, true};
    const Work drag{480000/hz, 130, 5, true};
    const Work light{1000, 70, 5};
    r.run(3200);
    CHECK(r.cpu.currentTier == 0 && r.level == 1);
    r.run(100, drag);
    CHECK(r.cpu.currentTier == 4 && r.level == 2);
    r.run(200, heavy);
    CHECK(r.cpu.currentTier == 5 && r.level == 6);
    const auto held = r.run(2000, drag);
    CHECK(held.burst <= 4 && held.cpuChanges == 1 && r.cpu.currentTier == 4 && r.level == 2);
    const auto released = r.run(2400, light);
    CHECK(released.gpuChanges == 1 && r.level == 1 && r.cpu.currentTier == 1);

    // A GPU-heavy drag with cheap CPU flushes first forces EPSS to yield.
    // Fluctuation at 60 C must then settle both voters, even under demand.
    Work render{4000, 320, 88, true, 520, 580};
    r.run(200, render);
    CHECK(r.level == 6 && r.cpu.currentTier == 3 && r.cpu.gpuYield);
    // A missing CPU sensor and recovery inside the GPU yield band.
    r.run(100, {4000, 320, 88, true, 0, 570});
    CHECK(r.level == 6 && r.cpu.currentTier == 0);
    r.run(200, {4000, 320, 88, true, 520, 570});
    CHECK(r.level == 6 && r.cpu.currentTier == 3);
    render.gpuTemp = dcvs::warm;
    render.ripple = true;
    const auto warm = r.run(1800, render);
    CHECK(warm.gpuChanges == 1 && warm.cpuChanges == 1 && r.level == 4 && r.cpu.currentTier == 5);
    r.run(200, {4000, 320, 88, true, 520, 650});
    CHECK(r.level == 1 && r.cpu.currentTier == 3);
    r.run(200, {4000, 320, 88, true, 730, 560});
    CHECK(r.level == 1 && r.cpu.currentTier == 1);
    r.run(200, heavy);
    CHECK(r.level == 6 && r.cpu.currentTier == 5);

    // Even continuous fresh work must wait for cool, valid samples after
    // a stall that ages out both CP anchors.
    r.nextGpu = r.ms + 600;
    r.run(700, heavy);
    CHECK(r.level == 1 && r.cpu.currentTier == 5);
    r.run(100, heavy);
    CHECK(r.level == 6 && r.cpu.currentTier == 5);

    // Neither a busy counter without submits nor a delayed notification
    // from a short drag should extend demand into the next idle interval.
    r.run(200, {0, 70, 90});
    CHECK(r.level == 1);
    r.run(2000, {0, 70, 90});
    CHECK(r.level == 1 && r.cpu.currentTier == 0);
    r.nextGpu = r.ms + 200;
    r.run(40, drag);
    r.run(160, {0, 70, 90});
    CHECK(r.level == 1);
    r.run(200, heavy);
    CHECK(r.level == 6 && r.cpu.currentTier == 5);
    std::printf("%u Hz: drag G5 polls %u, warm CPU/GPU changes %u/%u\n",
                hz, held.burst, warm.cpuChanges, warm.gpuChanges);
}

static void warmDeadlines(unsigned hz) {
    Replay r{hz};
    const unsigned target = hz == 60 ? gkepss::kFrame60TargetUs : gkepss::kFrame120TargetUs;
    Work w{target-1, 130, 88, true, 520, dcvs::warm-1};
    auto gpuPoll = [&] { r.run(r.nextGpu - r.ms, w); };
    r.run(500, w);
    CHECK(r.level == 6 && r.cpu.currentTier == 3);

    // The warm cap takes the GPU below the EPSS yield threshold. A drag
    // one microsecond below target should regain G4 on the next CPU poll.
    w.gpuTemp = dcvs::warm;
    gpuPoll();
    r.run(20, w);
    CHECK(r.level == 4 && r.cpu.currentTier == 4);
    const auto start = r.lastPresent;
    const auto steady = r.run(60000, w);
    CHECK(steady.frames == 60*hz && r.lastPresent - start == 60000000);
    CHECK(!steady.cpuChanges && !steady.gpuChanges);
    ++w.costUs;
    r.run(40, w);
    CHECK(r.level == 4 && r.cpu.currentTier == 5);
    --w.costUs;
    r.run(100, w);
    CHECK(r.level == 4 && r.cpu.currentTier == 4);

    // Two samples below warm retain the cap. The third restores GPU
    // demand and CPU yield. Cooling further releases the yield again.
    --w.gpuTemp;
    gpuPoll();
    gpuPoll();
    CHECK(r.level == 4 && r.cpu.currentTier == 4);
    gpuPoll();
    r.run(20, w);
    CHECK(r.level == 6 && r.cpu.currentTier == 3);
    w.gpuTemp = dcvs::cool;
    gpuPoll();
    r.run(20, w);
    CHECK(r.level == 6 && r.cpu.currentTier == 4);
}

int main() {
    interaction(60);
    interaction(120);
    warmDeadlines(60);
    warmDeadlines(120);
    // Legacy swaps and timed presents are separate counters in GaokunPerf.
    // Every 100 ms a swap-only poll has delta 3. It must not renew G5
    // forever between cheap presents. Allow 500 ms (25 polls) to settle.
    Replay r{30, 120};
    r.run(20, {1000, 340, 5});
    const auto mixed = r.run(10000, {1000, 70, 5});
    std::printf("120 Hz swaps + 30 Hz presents: G5 polls %u, end G%u/L%u\n",
                mixed.burst, r.cpu.currentTier, r.level);
    CHECK(r.cpu.currentTier == 1 && mixed.burst < 25 && r.level == 1);
    return failures ? 1 : 0;
}
