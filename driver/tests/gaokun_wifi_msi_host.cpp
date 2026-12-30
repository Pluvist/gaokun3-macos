// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "GaokunWifiMsi.h"
#include <cassert>
#include <cstdio>

namespace {

using namespace gaokun_wifi_msi;

void testSilentMsiRecovery() {
    Controller ctl{};
    assert(ctl.beginAttach());
    assert(ctl.finishAttach(0));
    assert(!ctl.live());          // still polling until first valid MSI
    assert(!ctl.pollIrqMode(0));

    // 1. One valid MSI arrives -> enters interrupt-driven mode.
    uint32_t cleared = 0, wakes = 0, masks = 0, disables = 0;
    ctl.handleIrq(
        []() { return true; },
        []() { return 0x00000010u; },
        [&](uint32_t s) { cleared |= s; },
        [&]() { ++disables; },
        [&]() { ++masks; },
        [&]() { ++wakes; });
    assert(cleared == 0x10u && wakes == 1 && masks == 0 && disables == 0);
    assert(ctl.live());
    assert(ctl.takePending() == 0x10u);
    assert(!ctl.pollIrqMode(100)); // catch completions preceding first MSI
    assert(ctl.pollIrqMode(101));
    assert(ctl.waitBudget(120, 1000) == 30);
    assert(ctl.waitBudget(122, 3) == 3);
    assert(ctl.waitBudget(149, 1000) == 1);
    assert(ctl.waitBudget(150, 1000) == 0);
    assert(!ctl.pollIrqMode(150));
    assert(ctl.pollIrqMode(151));
    assert(ctl.snapshot().fallbackPolls == 1);
}

void testTxActivityWithSilentRxMsi() {
    // 1 s of TX vectors, spurious interrupts, or nonstop nested pumps.
    // RX never signals. No explicit idle/timeout callback is made.
    for (unsigned scenario=0; scenario<3; ++scenario) {
        Controller ctl{};
        assert(ctl.beginAttach() && ctl.finishAttach(0));
        unsigned wakes=0, sweeps=0;
        auto deliver=[&](uint32_t vector) {
            ctl.handleIrq([](){return true;}, [=](){return vector;},
                          [](uint32_t){}, [](){}, [](){}, [&](){++wakes;});
        };
        deliver(1);
        assert(!ctl.pollIrqMode(100));
        assert(ctl.takePending()==1);
        for (uint64_t t=101; t<=1100; ++t) {
            if (scenario==0) deliver(2);
            if (scenario==1) deliver(0);
            if (!ctl.pollIrqMode(t)) {
                assert((t-100)%kFallbackPollMs==0);
                ++sweeps;
            }
            assert(ctl.takePending()==(scenario==0 ? 2u : 0u));
        }
        assert(sweeps==1000/kFallbackPollMs && sweeps==ctl.snapshot().fallbackPolls);
        assert(wakes==(scenario==0 ? 1001u : 1u));
    }
}

void testBurstWakeHandoff() {
    Controller ctl{};
    assert(ctl.beginAttach() && ctl.finishAttach(0));
    bool signalled = false;
    unsigned wakes = 0, clears = 0;
    auto deliver = [&](uint32_t vector) {
        ctl.handleIrq([] { return true; }, [=] { return vector; },
                      [&](uint32_t v) { assert(v && v == vector); ++clears; },
                      [] { assert(false); }, [] { assert(false); },
                      [&] { ++wakes; signalled = true; });
    };

    // One wake has already been consumed by msiWait. More vectors arrive
    // before the pump exchanges pending, including repeats of the first.
    deliver(1);
    assert(signalled && wakes == 1);
    signalled = false;
    assert(!ctl.pollIrqMode(100));
    for (unsigned i = 0; i < 32; ++i) {
        deliver(1u << i);
        deliver(0);
        deliver(1u << i);
    }
    assert(ctl.takePending() == UINT32_MAX && !ctl.takePending());
    assert(clears == 65 && ctl.snapshot().count == 97 && ctl.snapshot().bits == UINT32_MAX);
    assert(!signalled && wakes == 1); // no stale wake for a now-empty pump
    assert(ctl.waitBudget(100, 1000) == kFallbackPollMs);

    // A repeated vector after the exchange must wake immediately, even if
    // it has been seen before and the next sweep is only one tick away.
    deliver(1);
    assert(signalled && wakes == 2);
    signalled = false;
    deliver(0x80000000u);
    assert(ctl.pollIrqMode(149));
    assert(ctl.takePending() == 0x80000001u && !signalled && wakes == 2);
    assert(ctl.waitBudget(149, 1000) == 1);
    assert(ctl.waitBudget(150, 1000) == 0 && !ctl.pollIrqMode(150));
    assert(ctl.snapshot().fallbackPolls == 1);
    assert(ctl.waitBudget(150, 1000) == kFallbackPollMs);
}

void testDelayedWakePublisher() {
    // Pause the first producer just before its wake reaches the wait event.
    // A second completed IRQ must be able to wake the pump independently.
    for (unsigned i = 0; i < 64; ++i) {
        Controller ctl{};
        assert(ctl.beginAttach() && ctl.finishAttach(0));
        const uint32_t bit = 1u << (i % 32);
        const bool refill = i >= 32;
        bool secondSignalled = false;
        auto up = [] { return true; };
        auto fail = [] { assert(false); };
        auto repeated = [&] {
            ctl.handleIrq(up, [=] { return bit; }, [=](uint32_t v) { assert(v == bit); },
                          fail, fail, [&] { secondSignalled = true; });
        };
        ctl.handleIrq(up, [] { return 1u; }, [](uint32_t v) { assert(v == 1); },
                      fail, fail, [&] {
                          repeated();
                          assert(secondSignalled);
                          assert(ctl.takePending() == (1u | bit));
                          if (refill) {
                              secondSignalled = false;
                              repeated(); // new batch while original wake is still in flight
                              assert(secondSignalled);
                          }
                      });
        if (refill) assert(ctl.takePending() == bit);
        // A late return from the original callback must not mark the next
        // batch as already signalled, even with the same vector.
        secondSignalled = false;
        repeated();
        assert(secondSignalled && ctl.takePending() == bit && !ctl.takePending());
        assert(ctl.snapshot().count == 3u + unsigned(refill));
    }
}

void testPendingAndFailure() {
    Controller interrupted{};
    assert(interrupted.beginAttach());
    assert(!interrupted.beginQuiesce());
    assert(!interrupted.finishAttach(0) && !interrupted.live());
    Controller failed{};
    assert(failed.beginAttach() && !failed.finishAttach(-1));
    assert(!failed.live() && !failed.beginQuiesce());
    assert(failed.waitBudget(510, 99)==1);
    Controller ctl{};
    assert(ctl.beginAttach() && ctl.finishAttach(0));
    auto deliver=[&](uint32_t vector) {
        ctl.handleIrq([](){return true;}, [=](){return vector;},
                      [](uint32_t){}, [](){}, [](){}, [](){});
    };
    deliver(1);
    assert(!ctl.pollIrqMode(100));
    deliver(8);
    deliver(0x80000000u);
    assert(ctl.takePending()==0x80000009u);
    assert(!ctl.takePending());
    ctl.count=UINT32_MAX;
    deliver(2);
    assert(ctl.snapshot().count==0 && ctl.live());
    assert(!ctl.pollIrqMode(150));
    assert(ctl.takePending()==2);
    unsigned clears=0;
    ctl.handleIrq([](){return true;}, [&](){ctl.beginQuiesce(); return 4u;},
                  [&](uint32_t){++clears;}, [](){}, [](){}, [](){});
    assert(clears==0 && ctl.takePending()==0 && !ctl.live());
}

void testConcurrentStormDuringAttach() {
    Controller ctl{};
    assert(ctl.beginAttach());
    uint32_t disables = 0, masks = 0;
    // Simulate empty-IRQ storm firing on another CPU before armcpu_spi_attach returns.
    for (uint32_t i = 0; i <= kEmptyStormLimit; ++i) {
        ctl.handleIrq(
            []() { return true; },
            []() { return 0u; },
            [](uint32_t) {},
            [&]() { ++disables; },
            [&]() { ++masks; },
            []() {});
    }
    assert(disables == 0 && masks == 1); // programming still belongs to the worker
    assert(ctl.snapshot().state == Quiesced);
    // Worker's finishAttach(0) MUST NOT overwrite Quiesced back to Active!
    assert(!ctl.finishAttach(0));
    ctl.cleanup([](){return true;}, [&](){++disables;}, [&](){++masks;}, [](){});
    assert(disables == 1 && masks == 1);
    assert(ctl.snapshot().state == Quiesced);
    assert(!ctl.live());
    assert(!ctl.pollIrqMode(0));
}

void testQuiesceAndLateIrqOnLinkLoss() {
    Controller ctl{};
    assert(ctl.beginAttach());
    assert(ctl.finishAttach(0));
    ctl.handleIrq([]() { return true; }, []() { return 0x8u; },
                  [](uint32_t) {}, []() {}, []() {}, []() {});
    assert(ctl.live());

    // Shutdown transitions Active -> Quiesced once.
    assert(ctl.beginQuiesce());
    assert(!ctl.beginQuiesce());  // idempotent
    assert(!ctl.live());

    // Late IRQ after quiesce or link loss MUST NOT touch DBI.
    uint32_t dbiTouches = 0, masks = 0, wakes = 0;
    ctl.handleIrq(
        []() { return false; },
        [&]() { ++dbiTouches; return 0xffffffffu; },
        [&](uint32_t) { ++dbiTouches; },
        [&]() { ++dbiTouches; },
        [&]() { ++masks; },
        [&]() { ++wakes; });
    assert(dbiTouches == 0 && masks == 0 && wakes == 0);

    // Also verify live controller seeing link loss mid-run does not touch DBI.
    Controller ctl2{};
    assert(ctl2.beginAttach());
    assert(ctl2.finishAttach(0));
    dbiTouches = masks = wakes = 0;
    ctl2.handleIrq(
        []() { return false; },
        [&]() { ++dbiTouches; return 0xffffffffu; },
        [&](uint32_t) { ++dbiTouches; },
        [&]() { ++dbiTouches; },
        [&]() { ++masks; },
        [&]() { ++wakes; });
    assert(dbiTouches == 0 && masks == 1 && wakes == 1);
    assert(ctl2.snapshot().state == Quiesced);
}

void testStopOwnership() {
    for (int scenario=0; scenario<16; ++scenario) {
        const bool up=scenario&1, late=scenario&2, attaching=scenario&4, refused=scenario&8;
        if (refused && (!attaching || late)) continue;
        Controller ctl{};
        bool stopping=false;
        unsigned masked=0, disabled=0, wakes=0;
        auto link=[&](){return up;};
        auto mask=[&](){assert(!masked && !wakes); ++masked;};
        auto disable=[&](){assert(masked && !wakes && up); ++disabled;};
        auto wake=[&](){assert(masked); ++wakes;};
        auto irq=[&](){
            ctl.handleIrq(link, [](){assert(false); return 1u;}, [](uint32_t){assert(false);},
                          disable, mask, wake, stopping);
        };
        auto stop=[&](){ctl.shutdown(link,disable,mask,wake);};
        assert(ctl.beginAttach());
        if (!attaching) assert(ctl.finishAttach(0));
        stopping=true;
        if (late) irq(); // between publishing software stop and the explicit shutdown
        stop();
        stop();
        if (attaching) {
            assert(!ctl.finishAttach(refused ? -1 : 0));
            if (!refused) ctl.cleanup(link,disable,mask,wake);
        }
        irq();
        stop();
        assert(masked==unsigned(!refused) && wakes==masked && disabled==unsigned(up && !refused));
        assert(!ctl.beginAttach() && !ctl.live());
    }
    Controller off{};
    off.shutdown([](){return true;}, [](){assert(false);}, [](){assert(false);}, [](){assert(false);});
    assert(!off.beginAttach());
}

} // namespace

int main() {
    testDelayedWakePublisher();
    testStopOwnership();
    testSilentMsiRecovery();
    testTxActivityWithSilentRxMsi();
    testBurstWakeHandoff();
    testPendingAndFailure();
    testConcurrentStormDuringAttach();
    testQuiesceAndLateIrqOnLinkLoss();
    std::printf("PASS gaokun_wifi_msi_host\n");
    return 0;
}
