// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>

namespace gaokun_wifi_msi {

enum State : uint32_t {
    Off = 0,
    Attaching = 1,
    Active = 2,
    Quiesced = 3,
};

constexpr uint32_t kEmptyStormLimit = 100000;
constexpr unsigned kFallbackPollMs = 50;

struct Snapshot {
    uint32_t state;
    uint32_t count;
    uint32_t bits;
    uint32_t fallbackPolls;
    bool live;
};

struct Controller {
    uint32_t state = Off;
    uint32_t masked = 0;
    uint32_t count = 0;
    uint32_t bits = 0;
    // The low 32 bits are vectors. Only the first producer owns kWaking.
    // kBatch without kWaking proves its wake completed before this drain.
    static constexpr uint64_t kBatch = uint64_t(1) << 32;
    static constexpr uint64_t kWaking = uint64_t(1) << 33;
    uint64_t pending = 0;
    uint32_t empty = 0;
    uint32_t fallbackPolls = 0;
    // Owned exclusively by the Wi-Fi pump (including its nested waits).
    uint64_t nextSweepMs = 0;

    bool live() const {
        return __atomic_load_n(&state, __ATOMIC_ACQUIRE) == Active &&
            __atomic_load_n(&bits, __ATOMIC_ACQUIRE) != 0;
    }

    Snapshot snapshot() const {
        const uint32_t st = __atomic_load_n(&state, __ATOMIC_ACQUIRE);
        const uint32_t cnt = __atomic_load_n(&count, __ATOMIC_ACQUIRE);
        const uint32_t b = __atomic_load_n(&bits, __ATOMIC_ACQUIRE);
        const uint32_t fb = __atomic_load_n(&fallbackPolls, __ATOMIC_ACQUIRE);
        return {st, cnt, b, fb, st == Active && b != 0};
    }

    bool beginAttach() {
        uint32_t expected = Off;
        return __atomic_compare_exchange_n(
            &state, &expected, Attaching, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
    }

    // Complete attachment after armcpu_spi_attach returns rc.
    // Preserves a concurrent transition to Quiesced (e.g. storm guard or shutdown).
    bool finishAttach(int rc) {
        if (rc != 0) {
            __atomic_store_n(&state, Quiesced, __ATOMIC_RELEASE);
            return false;
        }
        uint32_t expected = Attaching;
        return __atomic_compare_exchange_n(
            &state, &expected, Active, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
    }

    // Only a completed registration owns the SPI. If stopped during
    // registration, the attaching worker masks it on a successful return.
    bool beginQuiesce() {
        const uint32_t prev = __atomic_exchange_n(&state, Quiesced, __ATOMIC_ACQ_REL);
        return prev == Active;
    }

    // A delivered IRQ proves SPI ownership even before attach returns.
    // The worker alone finalizes a cancelled attachment after programming.
    template <class Mask>
    void maskOnce(Mask mask) {
        if (!__atomic_exchange_n(&masked, 1u, __ATOMIC_ACQ_REL)) mask();
    }

    template <class Link, class Disable, class Mask, class Wake>
    void cleanup(Link link, Disable disable, Mask mask, Wake wake) {
        maskOnce(mask);
        if (link()) disable();
        wake();
    }

    template <class Link, class Disable, class Mask, class Wake>
    void shutdown(Link link, Disable disable, Mask mask, Wake wake) {
        if (beginQuiesce()) cleanup(link, disable, mask, wake);
    }

    // link() is physical accessibility, independent of the software stop.
    template <class HealthyFn, class ReadStatusFn, class ClearStatusFn,
              class DisableDbiFn, class MaskSpiFn, class WakeFn>
    void handleIrq(HealthyFn &&link, ReadStatusFn &&readStatus,
                   ClearStatusFn &&clearStatus, DisableDbiFn &&disableDbi,
                   MaskSpiFn &&maskSpi, WakeFn &&wake, bool stopping = false) {
        const uint32_t st = __atomic_load_n(&state, __ATOMIC_ACQUIRE);
        if (st == Off || st == Quiesced) return;
        auto stopIrq = [&](bool up) {
            if (beginQuiesce()) {
                cleanup([&]() { return up && link(); }, disableDbi, maskSpi, wake);
            } else if (st == Attaching) {
                maskOnce(maskSpi);
            }
        };
        if (stopping) { stopIrq(true); return; }
        if (!link()) { stopIrq(false); return; }
        if (__atomic_load_n(&state, __ATOMIC_ACQUIRE) == Quiesced) return;
        const uint32_t status = readStatus();
        if (__atomic_load_n(&state, __ATOMIC_ACQUIRE) == Quiesced) return;
        __atomic_add_fetch(&count, 1u, __ATOMIC_RELAXED);
        if (status) {
            if (!link()) { stopIrq(false); return; }
            clearStatus(status);
            // Reserve the empty batch through the end of wake(). If another
            // producer is still waking, signal independently. Never spin in IRQ.
            // The load only avoids a failed CAS in a burst. Always decide
            // from the publishing RMW, since the pump may drain in between.
            uint64_t previous = __atomic_load_n(&pending, __ATOMIC_RELAXED);
            const bool owner = !previous && __atomic_compare_exchange_n(
                &pending, &previous, kWaking | kBatch | status, false,
                __ATOMIC_RELEASE, __ATOMIC_RELAXED);
            if (!owner) previous = __atomic_fetch_or(&pending, status, __ATOMIC_ACQ_REL);
            __atomic_fetch_or(&bits, status, __ATOMIC_RELEASE);
            __atomic_store_n(&empty, 0u, __ATOMIC_RELEASE);
            if ((previous & (kWaking | kBatch)) != kBatch) wake();
            if (owner) __atomic_fetch_and(&pending, ~kWaking, __ATOMIC_RELEASE);
        } else {
            const uint32_t e = __atomic_add_fetch(&empty, 1u, __ATOMIC_ACQ_REL);
            if (e > kEmptyStormLimit) stopIrq(true);
        }
    }

    // Decide at the actual lx_pump poll, not on return from a sleep. A TX
    // interrupt says nothing about RX. Neither interrupts nor timer wakeups
    // move the deadline. Sweep once at the polling -> IRQ handoff as well.
    bool pollIrqMode(uint64_t nowMs) {
        if (!live()) return false;
        if (nowMs < nextSweepMs) return true;
        if (nextSweepMs) __atomic_add_fetch(&fallbackPolls, 1u, __ATOMIC_RELAXED);
        nextSweepMs = nowMs + kFallbackPollMs;
        return false;
    }

    unsigned waitBudget(uint64_t nowMs, unsigned requested) const {
        if (!live()) return requested > 1 ? 1 : requested;
        if (nowMs >= nextSweepMs) return 0;
        const uint64_t left = nextSweepMs - nowMs;
        return left < requested ? static_cast<unsigned>(left) : requested;
    }

    bool hasPending() const {
        // An owner can still be returning from wake() after a drain.
        // Only vector bits represent work for the next pump.
        return static_cast<uint32_t>(__atomic_load_n(&pending, __ATOMIC_ACQUIRE)) != 0;
    }

    uint32_t takePending() {
        // Invalidate the batch, retaining an in-flight owner's reservation.
        // Its late return can only clear kWaking, never acknowledge a new batch.
        return static_cast<uint32_t>(__atomic_fetch_and(&pending, kWaking, __ATOMIC_ACQ_REL));
    }
};

} // namespace gaokun_wifi_msi
