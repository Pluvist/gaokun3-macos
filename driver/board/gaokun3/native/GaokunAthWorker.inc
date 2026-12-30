// SPDX-License-Identifier: BSD-2-Clause-Patent
// Included inside the pinned Gts8WifiStack.cpp platform adapter.
#include "GaokunWifiBoot.h"
#include "GaokunWifiMsi.h"
extern "C" void gaokun_wifi_power_ready(void);
extern "C" void nw_wifi_rx_state(char *, int);
extern "C" int gaokun_ath_file(const char *, const uint8_t **, size_t *);
extern "C" bool gaokun_ath_healthy(void);
extern "C" bool gaokun_ath_irq_link(void);
extern "C" bool gaokun_ath_stopping(void);
extern "C" void gaokun_ath_report(unsigned, int, unsigned, unsigned, unsigned, unsigned, unsigned);
extern "C" bool gaokun_ath_bind(const uint8_t *);
extern "C" void gaokun_ath_fail(int);
extern "C" int armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *) __attribute__((weak_import));
extern "C" IOReturn armcpu_spi_mask(uint32_t, bool) __attribute__((weak_import));

// SC8280XP PCIe4 (WCN6855) DesignWare RC internal MSI receiver:
// DBI = 0x30000000, msi0 = GIC_SPI 141 (INTID 32 + 141 = 173, level-high).
constexpr uint64_t kWifiDbi = 0x30000000ULL;
constexpr uint32_t kMsiAddrLo = 0x820, kMsiAddrHi = 0x824, kMsiEnable0 = 0x828, kMsiMask0 = 0x82c, kMsiStatus0 = 0x830, kMsiSpi = 141;
struct MsiWindow { IOMemoryMap *map; volatile uint32_t *va; };
MsiWindow gMsiDbi;
// The terminal notification belongs to this receiver, including polling mode.
struct WorkerMsi : gaokun_wifi_msi::Controller {
    uint32_t stopNotified = 0;
} gMsi;
constexpr auto &gMsiStopNotified = gMsi.stopNotified;
volatile uint32_t gMsiWake;

// IRQ cleanup and the board stop may each reach the terminal wake first.
// Only the winner signals. gMsiWake still carries the publication ordering.
bool msiClaimStopWake() {
    return !__atomic_exchange_n(&gMsiStopNotified, 1u, __ATOMIC_RELAXED);
}
bool cfgValid(uint32_t off, int size) {
    return (size == 1 || size == 2 || size == 4) && off < 4096 &&
        !(off & (unsigned(size)-1)) && gaokun_ath_healthy();
}
void logLine(int, const char *) {} // no Linux log containing device IDs or keys
void gaokun_wifi_wake_irq() {
    // TX, control and shutdown keep one wake per burst. Only 1 means
    // already signalled. Publish every producer's work, even on coalescing.
    if (__atomic_exchange_n(&gMsiWake, 1u, __ATOMIC_ACQ_REL) != 1u)
        thread_wakeup(event_t(&gMsiWake));
}
constexpr uint32_t kMsiWaitArmed = 2u; // 0 running, 1 signalled, 2 wait registered
void msiDisableDbi() {
    if (gMsiDbi.va && gaokun_ath_irq_link()) {
        gMsiDbi.va[kMsiEnable0 / 4] = 0;
        __asm__ volatile("dsb sy" ::: "memory");
    }
}
void msiMaskSpi() {
    if (armcpu_spi_mask) (void)armcpu_spi_mask(32 + kMsiSpi, true);
}
void msiQuiesce() {
    // Even a polling worker can be asleep after a failed attach or storm.
    const bool active = gMsi.beginQuiesce();
    const bool notify = gaokun_ath_stopping() ? msiClaimStopWake() : active;
    if (active)
        gMsi.cleanup(gaokun_ath_irq_link, msiDisableDbi, msiMaskSpi,
                     [notify]() { if (notify) gaokun_wifi_wake_irq(); });
    else if (notify)
        gaokun_wifi_wake_irq();
}
void halt() {
    msiQuiesce();
    gaokun_ath_fail(EIO);
    for (;;) IOSleep(10000);
}
void msiIrq(void *) {
    const bool stopping = gaokun_ath_stopping();
    gMsi.handleIrq(
        []() { return gMsiDbi.va != nullptr && gaokun_ath_irq_link(); },
        []() {
            const uint32_t s = gMsiDbi.va[kMsiStatus0 / 4];
            __asm__ volatile("dsb ld" ::: "memory");
            return s;
        },
        [](uint32_t s) {
            gMsiDbi.va[kMsiStatus0 / 4] = s; // W1C before EOI
            __asm__ volatile("dsb sy" ::: "memory");
        },
        []() { msiDisableDbi(); },
        []() { msiMaskSpi(); },
        [stopping]() {
            if (stopping && !msiClaimStopWake()) return;
            // In hard IRQ context only enter the scheduler for a parked
            // worker. A running worker sees the sticky signal before sleep.
            if (__atomic_exchange_n(&gMsiWake, 1u, __ATOMIC_ACQ_REL) == kMsiWaitArmed)
                thread_wakeup(event_t(&gMsiWake));
        }, stopping);
}
int msiAttach() {
    if (!armcpu_spi_attach || !armcpu_spi_mask) return -78;
    if (!gaokun_ath_healthy()) return -EIO;
    if (!gMsiDbi.va) {
        IODeviceMemory *memory = IODeviceMemory::withRange(kWifiDbi, 0x1000);
        gMsiDbi.map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
        if (memory) memory->release();
        if (!gMsiDbi.map) return -ENOMEM;
        if (gMsiDbi.map->getPhysicalAddress() != kWifiDbi || gMsiDbi.map->getLength() != 0x1000 ||
            !gMsiDbi.map->getVirtualAddress()) {
            gMsiDbi.map->release();
            gMsiDbi.map = nullptr;
            return -EIO;
        }
        gMsiDbi.va = reinterpret_cast<volatile uint32_t *>(gMsiDbi.map->getVirtualAddress());
    }
    if (!gMsi.beginAttach()) return -EBUSY;
    // Do not touch the receiver if another handler owns this SPI.
    const int rc = armcpu_spi_attach(32 + kMsiSpi, false, msiIrq, nullptr, nullptr, nullptr);
    if (rc) {
        (void)gMsi.finishAttach(rc);
        return rc;
    }
    // Publish Active only after the final enable write. A stop during
    // registration/programming leaves all receiver cleanup to this worker.
    auto cancel = []() {
        (void)gMsi.beginQuiesce();
        gMsi.cleanup(gaokun_ath_irq_link, msiDisableDbi, msiMaskSpi, gaokun_wifi_wake_irq);
        return -EIO;
    };
    if (gMsi.snapshot().state != gaokun_wifi_msi::Attaching || !gaokun_ath_healthy())
        return cancel();
    gMsiDbi.va[kMsiEnable0 / 4] = 0;
    __asm__ volatile("dsb sy" ::: "memory");
    gMsiDbi.va[kMsiAddrLo / 4] = uint32_t(gMem.pa);
    gMsiDbi.va[kMsiAddrHi / 4] = uint32_t(gMem.pa >> 32);
    gMsiDbi.va[kMsiMask0 / 4] = 0;
    gMsiDbi.va[kMsiStatus0 / 4] = 0xffffffffu;
    if (gMsi.snapshot().state != gaokun_wifi_msi::Attaching || !gaokun_ath_healthy())
        return cancel();
    gMsiDbi.va[kMsiEnable0 / 4] = 0xffffffffu;
    __asm__ volatile("dsb sy" ::: "memory");
    if (!gMsi.finishAttach(0)) return cancel();
    return 0;
}
void msiWait(unsigned ms) {
    if (!__atomic_load_n(&gMsiWake, __ATOMIC_ACQUIRE)) {
        if (assert_wait_timeout(event_t(&gMsiWake), THREAD_UNINT, ms, NSEC_PER_MSEC) != THREAD_WAITING) return;
        // Publish the wait only after registration. A racing IRQ either
        // defeats this CAS or observes Armed and wakes the registered thread.
        // A vector can be published before its producer signals. Recheck
        // after arming and leave the vectors for the next pump.
        uint32_t running = 0;
        if (__atomic_compare_exchange_n(&gMsiWake, &running, kMsiWaitArmed, false,
                                        __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE) &&
            !gMsi.hasPending())
            thread_block(THREAD_CONTINUE_NULL);
        else
            clear_wait(current_thread(), THREAD_AWAKENED);
    }
    // Disarm on timeout or consume all signals before the next pump.
    (void)__atomic_exchange_n(&gMsiWake, 0u, __ATOMIC_ACQ_REL);
}
void poll() {
    if (!gaokun_ath_healthy()) halt();
    nw_wifi_irq_mode(gMsi.pollIrqMode(nowMs()));
    const uint32_t pending = gMsi.takePending();
    if (pending) nw_wifi_irq_pending(pending);
    nw_wifi_poll();
}
