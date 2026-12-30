// SPDX-License-Identifier: GPL-2.0-only
// clang++ -std=c++17 -Iboard/gaokun3/native tests/tcad_host.cpp
// Use --measure for a comparison build against the previous native include tree.
#include "Himax/GaokunSpiRetry.h"
#include <assert.h>
#include <initializer_list>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

namespace {
using namespace gaokun;

// GPIO175 latches the edge until the worker acknowledges it. Count IOSleep
// calls as a wake proxy, not CPU time. Thirds of a microsecond make both
// periods exact. Unsigned elapsed time crosses the simulated clock wrap.
struct Worker {
    static constexpr unsigned ms = 3000, read = 4300 * 3;
    uint32_t origin, now;
    unsigned hz, period, ack = 0, wakes = 0;
    SpiReportPace pace{};

    Worker(unsigned rate, uint32_t start, bool warm)
        : origin(start), now(start), hz(rate), period(3000000 / rate) {
        if (warm) pace.waitMs(true, 0);
    }
    uint32_t elapsed() const { return now - origin; }
    unsigned scan() const { return elapsed() / period; }
    void sleep(unsigned n) { ++wakes; now += n * ms; }

    // As in runSpi, a first debounce frame is busy even before a HID DOWN.
    void next(bool busy) {
        const bool idle = pace.isIdle(busy, 0);
        unsigned guard = pace.waitMs(busy, 0);
        if (idle) {
            if (const unsigned skip = pace.idleSkipMs(hz)) {
                sleep(skip);
                ack = scan();
            }
            guard = pace.idleWaitMs(hz);
        }
        const bool edge = waitForReport(guard, [&]{ return scan() != ack; },
                                        [&](unsigned n){ sleep(n); }, true);
        assert(edge);
        ack = scan();
        now += read;
    }
};

void measure(unsigned hz, bool warm, bool compare) {
    constexpr uint32_t start = UINT32_MAX - 10 * Worker::ms;
    Worker w(hz, start, warm);
    w.now += Worker::read; // first idle read, beginning at an edge
    const unsigned samples = (warm ? hz : 60U);
    const unsigned stride = hz / samples;
    for (unsigned i = 1; i <= samples; ++i) {
        w.next(false);
        assert(w.ack == i * stride);
    }
    assert(w.now < w.origin);

    // Sweep the phase of a 50 ms tap over the full idle polling interval.
    // A DOWN needs two distinct scans. The first empty scan delivers UP.
    unsigned downMax = 0, upMax = 0;
    for (unsigned offset = 1; offset <= w.period * stride; offset += 25) {
        Worker tap(hz, start, warm);
        tap.now += Worker::read;
        const unsigned lift = offset + 50 * Worker::ms;
        unsigned held = 0, down = 0, up = 0;
        for (unsigned i = 0; i < 12 && !up; ++i) {
            const unsigned prev = tap.ack;
            tap.next(held != 0);
            assert(tap.ack - prev == (held ? 1U : stride));
            const unsigned capture = tap.ack * tap.period;
            if (capture >= lift) up = tap.elapsed() - lift;
            else if (capture >= offset && ++held == 2) down = tap.elapsed() - offset;
        }
        assert(down && up);
        if (down > downMax) downMax = down;
        if (up > upMax) upMax = up;
    }
    printf("%u Hz %-4s reads=%u wakes=%u /1s, worst DOWN=%u us UP=%u us\n",
           hz, warm ? "warm" : "idle", samples, w.wakes, (downMax+2)/3, (upMax+2)/3);
    assert(downMax <= (stride+1)*w.period + Worker::read + Worker::ms);
    assert(upMax <= w.period + Worker::read + Worker::ms);
    if (!compare && !warm) assert(w.wakes <= (hz == 120 ? 330U : 630U));
}

void guardEdges() {
    for (unsigned limit : {0U, 2U, 10U, 12U, 18U}) {
        for (unsigned edge = 0; edge <= limit * 10 + 1; ++edge) {
            const uint32_t origin = UINT32_MAX - 7;
            uint32_t now = origin;
            const bool got = waitForReport(limit, [&]{ return now-origin >= edge; },
                [&](unsigned n) {
                    assert(n && n <= 2);
                    if (limit == 2 || limit == 10) assert(n == 1);
                    now += 10 * n;
                }, true);
            assert(got == (edge <= limit * 10));
            assert(now-origin <= limit * 10);
            if (!got) assert(now-origin == limit * 10);
            else {
                const bool paired = (limit == 18 && edge > 60 && edge <= 100) ||
                                    (limit == 12 && edge <= 40);
                assert(now-origin - edge < (paired ? 20U : 10U));
                // Mixed-rate replay after a missing interrupt: a weak edge
                // tap's confirmation at +7.8 ms must not wait until +9 ms.
                if (limit == 18 && edge == 78) assert(now-origin == 80);
            }
            if (!edge) assert(now == origin);
        }
    }
}

void retries(bool compare) {
    // Cold probe, including a terminal failure bubbling out of the inner
    // eight-read loop. The full and chunked paths use the same helper.
    unsigned opens = 0, closes = 0, reads = 0, slept = 0;
    auto delay = [&](unsigned n){ slept += n; };
    auto cold = [&](int failure) {
        opens = closes = reads = slept = 0;
        return startCheckedSpi(true, [&]{ ++opens; return true; }, [&] {
            SpiRetryOutcome outcome{};
            return sampleSpiWithRetry(8, 10, [&]{ ++reads; return failure; }, delay, outcome);
        }, [&]{ ++closes; }, delay);
    };
    const int io = cold(-10);
    printf("cold I/O failure rc=%d opens=%u closes=%u reads=%u retry sleeps=%u ms\n",
           io, opens, closes, reads, slept);
    if (!compare) {
        assert(io == -10 && opens == 1 && closes == 1 && reads == 1 && !slept);
        assert(cold(-4) == -4 && opens == 1 && closes == 1 && reads == 1 && !slept);
    }
    // A firmware reset needs a fresh open, never another read on the old one.
    assert(cold(-3) == -3 && opens == 3 && closes == 3 && reads == 3 && slept == 100);
    assert(cold(-2) == -2 && opens == 3 && closes == 3 && reads == 24 && slept == 310);
    assert(cold(1) == 1 && opens == 1 && !closes && reads == 1 && !slept);

    SpiResyncPolicy policy{};
    policy.useLinuxFrameLimit();
    SpiReportPace pace{};
    unsigned budget = 0;
    for (unsigned i = 1; i <= 20; ++i) {
        const auto action = policy.onSample(-1);
        if (i == 20) assert(action == kSpiFallbackI2c);
        else if (i % 5 == 0) assert(action == kSpiResync);
        else {
            assert(action == kSpiContinue);
            if (i < 5) budget += pace.waitMs(false, policy.consecutiveFailures);
        }
    }
    printf("idle failure guards before first resync=%u ms\n", budget);
    if (!compare) assert(budget <= 110);
    assert(policy.onSample(0) == kSpiContinue && !policy.resyncs);
    assert(policy.onSample(-3) == kSpiResync);
    assert(policy.onResyncOpenResult(false) == kSpiFallbackI2c);
}

void transitions() {
    unsigned calls = 0, slept = 0, restarts = 0, arms = 0, stage = 0;
    uint32_t blanks = UINT32_MAX - 7;
    auto delay = [&](unsigned n){ slept += n; };
    // Five blanks before restart and five after, with the latter crossing
    // the accumulator wrap. Return the first debounce sample to the worker.
    const int rc = resumeScan120([&] {
        if (++calls > 10) return 0;
        ++blanks;
        return -1;
    }, [&]{ return calls == 11; }, delay, [&]{ ++restarts; return true; },
       [&]{ ++arms; return true; }, [&]{ return blanks; }, [&](unsigned n){ stage = n; });
    assert(rc == 0 && calls == 11 && slept == 380 && restarts == 1 && arms == 1 && stage == 8);
    calls = slept = restarts = 0;
    assert(resumeScan120([&]{ ++calls; return -2; }, []{ return false; }, delay,
        [&]{ ++restarts; return false; }, []{ assert(false); return false; },
        []{ return 0U; }, [&](unsigned n){ stage = n; }) == -2);
    assert(calls == 5 && slept == 440 && restarts == 3 && stage == 3);
    calls = slept = 0;
    assert(checkScan120([&]{ return ++calls == 2 ? 1 : 0; }, []{ return false; }, delay) == 1);
    assert(calls == 2 && slept == 10);
}

void interruptedRecovery() {
    unsigned calls = 0, stage = 0, slept = 0;
    auto delay = [&](unsigned n){ slept += n; };
    auto forbidden = []{ assert(false); return false; };
    for (int failure : {-10, -4, -1}) {
        calls = slept = 0;
        // The final case has a pending debounce sample. Do not wait for
        // four more bad frames and restart under the emerging contact.
        assert(resumeScan120([&]{ ++calls; return failure; }, [&]{ return failure == -1; },
            delay, forbidden, forbidden, []{ return 0U; }, [&](unsigned n){ stage = n; }) == failure);
        assert(stage == 1 && slept == 300 && calls == 1);
    }

    ScanRecovery recovery{};
    recovery.arm(true);
    for (unsigned i = 0; i < 5; ++i) recovery.observe(true);
    bool idle = true;
    calls = slept = 0;
    assert(recovery.recover([&]{ return idle; }, [&]{ ++calls; return -1; },
        [&]{ idle = false; return true; }, delay, stage) == -1);
    assert(!recovery.armed && calls == 1 && slept == 300 && stage == 3);
}
} // namespace

int main(int argc, char **argv) {
    const bool compare = argc == 2 && !strcmp(argv[1], "--measure");
    for (unsigned hz : {60U, 120U}) {
        measure(hz, false, compare);
        measure(hz, true, compare);
    }
    guardEdges();
    retries(compare);
    transitions();
    if (!compare) interruptedRecovery();
    puts("PASS tcad_host");
}
