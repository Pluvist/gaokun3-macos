// SPDX-License-Identifier: BSD-2-Clause-Patent
// Replay GaokunTouch.cpp::runSpi()::waitIdle with the real waitForReport and
// SpiReportPace helpers. The clock injects scheduler oversleep and edge timing.
#include <cassert>
#include <cstdint>
#include <initializer_list>
#include <cstdio>
#include "Himax/GaokunSpiRetry.h"

namespace {
constexpr uint64_t kScanNs = 1000000000ULL / 120U;
constexpr uint64_t kPollNs = 1000000ULL;
constexpr uint64_t kEarliestNs = kScanNs - kPollNs;

struct Clock {
    unsigned sleeps = 0;
    unsigned oversleepMs = 0;
    uint64_t nowNs = 0;
    uint64_t edgeNs = 0;
    uint64_t irqAtNs = 0;
    bool pending = false;

    void sleep(unsigned ms) {
        nowNs += uint64_t(ms) * 1000000ULL;
        if (sleeps++ == 0U) nowNs += uint64_t(oversleepMs) * 1000000ULL;
    }
    bool isPending() const { return pending || (irqAtNs && nowNs >= irqAtNs); }
    void ackPending() { pending = false; irqAtNs = 0; }
};

struct ReplayResult { unsigned elapsedMs; bool low; unsigned acks; };

struct Replay {
    Clock clock;
    bool bounded = false;
    bool fastIdle = false;

    ReplayResult idleWait(unsigned panelHz) {
        gaokun::SpiReportPace pace{};
        const unsigned skip = pace.idleSkipMs(panelHz);
        unsigned guard = skip + pace.idleWaitMs(panelHz);
        const uint64_t edge = clock.edgeNs;
        const uint64_t start = clock.nowNs;
        const uint64_t guardStart = start;
        unsigned charged = 0;
        unsigned acks = 0;
        bool low = false;
        auto wait = [&](unsigned limit) {
            const unsigned already = charged;
            low = gaokun::waitForReport(limit,
                [&] { return clock.isPending(); },
                [&](unsigned ms) { clock.sleep(ms); }, true,
                [&] {
                    if (!bounded) return 0ULL;
                    const uint64_t elapsed=(clock.nowNs-guardStart)/1000000ULL;
                    return elapsed>already ? elapsed-already : 0ULL;
                });
            return low;
        };
        if (!edge) {
            wait(guard);
            return {(unsigned)((clock.nowNs-start)/1000000ULL),low,acks};
        }
        if (clock.isPending()) {
            low = true;
            return {(unsigned)((clock.nowNs-start)/1000000ULL),low,acks};
        }
        const uint64_t sinceEdge = clock.nowNs-edge;
        if (sinceEdge >= kEarliestNs) {
            wait(guard);
            return {(unsigned)((clock.nowNs-start)/1000000ULL),low,acks};
        }
        const bool decimate = skip && fastIdle;
        const unsigned lead = decimate ? skip : unsigned((kEarliestNs-sinceEdge)/kPollNs);
        if (!lead) {
            wait(guard);
            return {(unsigned)((clock.nowNs-start)/1000000ULL),low,acks};
        }
        clock.sleep(lead);
        charged += lead;
        guard -= lead;
        if (decimate && clock.isPending()) {
            uint64_t afterEdge=clock.nowNs-edge;
            if (afterEdge < kEarliestNs+kScanNs) {
                clock.ackPending();
                ++acks;
            }
        }
        wait(guard);
        return {(unsigned)((clock.nowNs-start)/1000000ULL),low,acks};
    }
};

void testIdleGuardAt60Hz() {
    Replay baseline{}, candidate{};
    baseline.clock.oversleepMs = candidate.clock.oversleepMs = 12U;
    const auto oldResult = baseline.idleWait(60U);
    candidate.bounded = true;
    const auto newResult = candidate.idleWait(60U);
    assert(oldResult.elapsedMs == 30U && newResult.elapsedMs == 18U);
    assert(!oldResult.low && !newResult.low);
    std::printf("60Hz idle guard: baseline=%ums candidate=%ums\n",
                oldResult.elapsedMs,newResult.elapsedMs);
}

void test120HzWithoutObservedEdgeUsesFullGuard() {
    Replay baseline{}, candidate{};
    baseline.clock.oversleepMs = candidate.clock.oversleepMs = 12U;
    const auto oldResult = baseline.idleWait(120U);
    candidate.bounded = true;
    const auto newResult = candidate.idleWait(120U);
    assert(oldResult.elapsedMs == 30U && newResult.elapsedMs == 18U);
    assert(!oldResult.low && !newResult.low);
    std::printf("120Hz no edge guard: baseline=%ums candidate=%ums\n",
                oldResult.elapsedMs,newResult.elapsedMs);
}
void testIdleGuardAt120HzAfterObservedFastEdge() {
    Replay baseline{}, candidate{};
    baseline.clock.oversleepMs = candidate.clock.oversleepMs = 12U;
    baseline.clock.edgeNs = candidate.clock.edgeNs = 1000000ULL;
    baseline.clock.nowNs = candidate.clock.nowNs = 4000000ULL;
    baseline.fastIdle = candidate.fastIdle = true;
    const auto oldResult = baseline.idleWait(120U);
    candidate.bounded = true;
    const auto newResult = candidate.idleWait(120U);
    assert(oldResult.elapsedMs == 30U && newResult.elapsedMs == 18U);
    assert(!oldResult.low && !newResult.low);
    std::printf("120Hz idle guard after edge: baseline=%ums candidate=%ums (skip=6ms, guard=12ms)\n",
                oldResult.elapsedMs,newResult.elapsedMs);
}

void testEarlyAndLateEdgesAfterSkip() {
    Replay earlyOld{}, earlyNew{}, lateOld{}, lateNew{};
    for (Replay *r : {&earlyOld,&earlyNew,&lateOld,&lateNew}) {
        r->clock.edgeNs = 1000000ULL;
        r->clock.nowNs = 4000000ULL;
        r->fastIdle = true;
    }
    earlyOld.clock.oversleepMs = earlyNew.clock.oversleepMs = 4U;
    earlyOld.clock.irqAtNs = earlyNew.clock.irqAtNs = 14000000ULL;
    lateOld.clock.oversleepMs = lateNew.clock.oversleepMs = 12U;
    lateOld.clock.irqAtNs = lateNew.clock.irqAtNs = 22000000ULL;
    earlyNew.bounded = lateNew.bounded = true;
    const auto earlyOldResult = earlyOld.idleWait(120U);
    const auto earlyNewResult = earlyNew.idleWait(120U);
    const auto lateOldResult = lateOld.idleWait(120U);
    const auto lateNewResult = lateNew.idleWait(120U);
    assert(earlyOldResult.acks == 1U && earlyNewResult.acks == 1U);
    assert(!earlyOldResult.low && !earlyNewResult.low);
    assert(earlyOldResult.elapsedMs == 22U && earlyNewResult.elapsedMs == 18U);
    assert(lateOldResult.acks == 0U && lateNewResult.acks == 0U);
    assert(lateOldResult.low && lateNewResult.low);
    assert(lateOldResult.elapsedMs == 18U && lateNewResult.elapsedMs == 18U);
    std::printf("120Hz edge window: early ack=%u %u/%ums %ums, late ack=%u wake=%ums %ums\n",
                earlyOldResult.acks,earlyNewResult.acks,earlyOldResult.elapsedMs,earlyNewResult.elapsedMs,
                lateNewResult.acks,lateOldResult.elapsedMs,lateNewResult.elapsedMs);
}
void testWakeEdgeRemainsImmediate() {
    Replay baseline{}, candidate{};
    baseline.clock.irqAtNs = candidate.clock.irqAtNs = 4000000ULL;
    const auto oldResult = baseline.idleWait(60U);
    candidate.bounded = true;
    const auto newResult = candidate.idleWait(60U);
    assert(oldResult.elapsedMs == 4U && newResult.elapsedMs == 4U);
    assert(oldResult.low && newResult.low);
    std::printf("latched wake edge: baseline=%ums candidate=%ums\n",
                oldResult.elapsedMs,newResult.elapsedMs);
}
} // namespace

int main() {
    testIdleGuardAt60Hz();
    test120HzWithoutObservedEdgeUsesFullGuard();
    testIdleGuardAt120HzAfterObservedFastEdge();
    testEarlyAndLateEdgesAfterSkip();
    testWakeEdgeRemainsImmediate();
    std::puts("PASS touch_idle_deadline_host (real waitForReport, observed 120Hz edge, timeout and wake replay)");
    return 0;
}
