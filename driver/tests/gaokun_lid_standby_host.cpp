// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <assert.h>
#include <stdio.h>
#include <stdint.h>
#include "GaokunBacklightLevels.h"
#include "GaokunLidStandby.h"

namespace {

void testBacklightLevelsAndBlank() {
    // Explicit off requests return 0 (blank); positive sub-floor clamps to floor (82).
    assert(gaokun_bl::clamp(-10) == 0u);
    assert(gaokun_bl::clamp(0) == 0u);
    assert(gaokun_bl::clamp(1) == gaokun_bl::floor);
    assert(gaokun_bl::clamp(81) == gaokun_bl::floor);
    assert(gaokun_bl::clamp(82) == gaokun_bl::floor);
    assert(gaokun_bl::clamp(2048) == 2048u);
    assert(gaokun_bl::clamp(5000) == gaokun_bl::ceiling);

    // CoreBrightness fixed-point 16.16 nits: <= 0 blanks, positive clamps >= floor.
    assert(gaokun_bl::nitsToLevel(-1, 5, 400) == 0u);
    assert(gaokun_bl::nitsToLevel(0, 5, 400) == 0u);
    assert(gaokun_bl::nitsToLevel(1, 5, 400) == gaokun_bl::floor);
    assert(gaokun_bl::nitsToLevel(5 << 16, 5, 400) == gaokun_bl::floor);
    assert(gaokun_bl::nitsToLevel(400 << 16, 5, 400) == gaokun_bl::ceiling);

    // milliNits reports 0 when blanked, min nits at floor, max at ceiling.
    assert(gaokun_bl::milliNits(0, 5, 400) == 0u);
    assert(gaokun_bl::milliNits(gaokun_bl::floor, 5, 400) == 5000u);
    assert(gaokun_bl::milliNits(gaokun_bl::ceiling, 5, 400) == 400000u);

    // Sysctl percentToLevel(0) stays at dimmest visible floor (82), never blanks.
    assert(gaokun_bl::percentToLevel(0) == gaokun_bl::floor);
    assert(gaokun_bl::percentToLevel(100) == gaokun_bl::ceiling);
    assert(gaokun_bl::levelToPercent(0) == -1);
    assert(gaokun_bl::levelToPercent(gaokun_bl::floor) == 0);
    assert(gaokun_bl::levelToPercent(gaokun_bl::ceiling) == 100);

    // Fade to 0 never emits forbidden 1..(floor-1) DBV values, landing on 0 at end.
    for (uint64_t t = 0; t < 500; t += 16) {
        const uint32_t v = gaokun_bl::fadeStepLevel(2000, 0, t, 500);
        assert(v >= gaokun_bl::floor && v <= gaokun_bl::ceiling);
    }
    assert(gaokun_bl::fadeStepLevel(2000, 0, 500, 500) == 0u);
    assert(gaokun_bl::fadeStepLevel(0, 2000, 0, 500) == gaokun_bl::floor);
    assert(gaokun_bl::fadeStepLevel(0, 2000, 500, 500) == 2000u);
    assert(gaokun_bl::fadeStepLevel(2000, 0, 0, 0) == 0u);
    // Repeated blank requests must never light an already dark panel.
    for (uint64_t t = 0; t <= 500; ++t)
        assert(gaokun_bl::fadeStepLevel(0, 0, t, 500) == 0u);
    assert(gaokun_bl::payload(0) == 0xff000051u);

    // Precheck distinguishes ready, transient command-engine busy, and hard DSI faults.
    using gaokun_bl::Precheck;
    assert(gaokun_bl::precheck(3u, 0x8u, 0u, 0u) == Precheck::Ready);
    assert(gaokun_bl::available(3u, 0x8u, 0u, 0u));
    assert(gaokun_bl::precheck(3u, 0x9u, 0u, 0u) == Precheck::TransientBusy);
    assert(gaokun_bl::precheck(3u, 0x2u, 0u, 0u) == Precheck::TransientBusy);
    assert(gaokun_bl::precheck(3u, 0x4u, 0u, 0u) == Precheck::TransientBusy);
    assert(gaokun_bl::precheck(3u, 0x80000008u, 0u, 0u) == Precheck::TransientBusy);
    assert(!gaokun_bl::available(3u, 0x1u, 0u, 0u));
    assert(gaokun_bl::precheck(UINT32_MAX, 0u, 0u, 0u) == Precheck::HardFault);
    assert(gaokun_bl::precheck(1u, 0u, 0u, 0u) == Precheck::HardFault);
    assert(gaokun_bl::precheck(3u, 0u, 1u, 0u) == Precheck::HardFault);
    assert(gaokun_bl::precheck(3u, 0u, 0u, 1u) == Precheck::HardFault);
}

void testLidDebounce() {
    using gaokun_standby::ClamshellAction;
    gaokun_standby::LidDebounce d{};

    // Booted open: no spurious clamshell notification.
    assert(d.observe(false) == ClamshellAction::None);
    assert(!d.stableClosed);
    assert(d.observe(false) == ClamshellAction::None);

    // Single close glitch is ignored when next sample is open.
    assert(d.observe(true) == ClamshellAction::None);
    assert(!d.stableClosed);
    assert(d.observe(false) == ClamshellAction::None);
    assert(!d.stableClosed);

    // 2 consecutive closed samples confirm Closed once.
    assert(d.observe(true) == ClamshellAction::None);
    assert(d.observe(true) == ClamshellAction::Closed);
    assert(d.stableClosed);
    assert(d.observe(true) == ClamshellAction::None);

    // Single open glitch ignored.
    assert(d.observe(false) == ClamshellAction::None);
    assert(d.stableClosed);
    assert(d.observe(true) == ClamshellAction::None);

    // Fault reset clears stale partial transition so recovery requires 2 clean samples.
    assert(d.observe(false) == ClamshellAction::None);
    d.resetPending();
    assert(d.observe(false) == ClamshellAction::None);
    assert(d.stableClosed);

    // 2nd consecutive post-reset open sample confirms Opened once.
    assert(d.observe(false) == ClamshellAction::Opened);
    assert(!d.stableClosed);
    assert(d.observe(false) == ClamshellAction::None);

    // Booted already closed reports Closed on first sample.
    gaokun_standby::LidDebounce bootedClosed{};
    assert(bootedClosed.observe(true) == ClamshellAction::Closed);
    assert(bootedClosed.stableClosed);
    assert(bootedClosed.observe(true) == ClamshellAction::None);

    // Bounded exponential EC fault backoff keeps lid polling alive.
    assert(gaokun_standby::ecBackoffMs(0u) == 250u);
    assert(gaokun_standby::ecBackoffMs(1u) == 250u);
    assert(gaokun_standby::ecBackoffMs(2u) == 250u);
    assert(gaokun_standby::ecBackoffMs(3u) == 500u);
    assert(gaokun_standby::ecBackoffMs(4u) == 1000u);
    assert(gaokun_standby::ecBackoffMs(5u) == 2000u);
    assert(gaokun_standby::ecBackoffMs(99u) == 2000u);
}

void testLidReadReplay(bool resetOnAnyError) {
    using namespace gaokun_standby;
    // All 3^8 traces, both with explicit fault resets at every gap and with
    // the actual EC worker's three-error backoff. Compare to a separate oracle:
    // adjacent matches or three agreeing readings without an intervening
    // opposite reading or full fault can confirm a transition.
    constexpr unsigned open = 0, closed = 1, failed = 2;
    constexpr uint32_t levels[] = {0u, gaokun_bl::floor, 1663u, gaokun_bl::ceiling};
    for (unsigned trace = 0; trace < 6561; ++trace) {
        LidDebounce d{};
        TouchLidGate gate{};
        bool known = false, expectedClosed = false;
        unsigned previous = failed, digits = trace;
        unsigned agreeing = 0, errors = 0;
        for (unsigned i = 0; i < 8; ++i, digits /= 3) {
            const unsigned poll = digits % 3;
            const bool wasClosed = expectedClosed;
            errors = poll == failed ? errors + 1 : 0;
            const bool reset = errors == 3 || (resetOnAnyError && poll == failed);
            if (reset || (poll == failed && !expectedClosed)) agreeing = 0;
            if (poll != failed) {
                const bool nextClosed = poll == closed;
                agreeing = nextClosed != expectedClosed ? agreeing + 1 : 0;
                if (!known || previous == poll || agreeing == 3) {
                    known = true;
                    expectedClosed = nextClosed;
                    agreeing = 0;
                }
            }
            previous = poll;
            const auto edge = wasClosed == expectedClosed ? ClamshellAction::None :
                              expectedClosed ? ClamshellAction::Closed : ClamshellAction::Opened;
            // Unrelated bits vary. Failed reads must ignore either value of bit 1.
            const bool openBit = poll == failed ? (i & 1u) != 0 : poll == open;
            const uint8_t raw = (i & 1u ? 0xfdu : 0u) | (openBit ? 2u : 0u);
            assert(d.observeEc(poll == failed ? -1 : 0, raw) == edge);
            if (reset) d.resetPending();
            assert(d.initialized == known && d.stableClosed == expectedClosed);
            const auto touch = !expectedClosed ? TouchAction::Pass :
                               wasClosed ? TouchAction::Drop : TouchAction::Release;
            assert(gate.step(d.stableClosed) == touch);
            for (uint32_t request : levels)
                assert(effectiveBacklightLevel(request, d.stableClosed) == (expectedClosed ? 0u : request));
        }
    }
}

void testTouchLidGateAndEffectiveBacklight() {
    using gaokun_standby::TouchAction;
    gaokun_standby::TouchLidGate gate{};

    assert(gate.step(false) == TouchAction::Pass);
    assert(gate.step(false) == TouchAction::Pass);

    // Closing lid emits one Release frame then Drops all subsequent contacts.
    assert(gate.step(true) == TouchAction::Release);
    assert(gate.step(true) == TouchAction::Drop);
    assert(gate.step(true) == TouchAction::Drop);

    // Reopening restores Pass immediately; re-closing emits Release again.
    assert(gate.step(false) == TouchAction::Pass);
    assert(gate.step(true) == TouchAction::Release);
    assert(gate.step(true) == TouchAction::Drop);

    // Effective backlight blanks when lid is closed while keeping level for wake.
    assert(gaokun_standby::effectiveBacklightLevel(1663, false) == 1663u);
    assert(gaokun_standby::effectiveBacklightLevel(1663, true) == 0u);
    assert(gaokun_standby::effectiveBacklightLevel(0, false) == 0u);
}

} // namespace

int main() {
    testBacklightLevelsAndBlank();
    testLidDebounce();
    testLidReadReplay(true);
    testLidReadReplay(false);
    testTouchLidGateAndEffectiveBacklight();
    puts("PASS gaokun_lid_standby_host (backlight blank/fade, lid debounce, touch lid gate)");
    return 0;
}
