// SPDX-License-Identifier: BSD-2-Clause-Patent
// GaokunGeniUart.h: SC8280XP QUP0 SE2 Qualcomm GENI UART FIFO/PIO transport
// implementing the UartTransport interface consumed by GaokunBtQca.h.
//
// Grounded in:
//   - .local/refs/QcaBluetooth-latest/src/qbt_geni_regs.h
//   - Linux v6.18 qcom_geni_serial.c, qcom-geni-se.c and soc/qcom/geni-se.h
//   - sc8280xp-huawei-gaokun3.dts: WCN6855 on &uart2 (988000.serial)
//   - board/gaokun3/native/GaokunGeniSpi.h (QUP0 SE FIFO safety contract)
//
// Hard Safety Invariants:
//   - Strictly FIFO/PIO mode ONLY: zero SE DMA, zero GPI DMA, zero apps_smmu access.
//   - Never writes to GPIO 133 (BT_EN) or GPIO 134 (WLAN_EN).
//   - Verifies GENI protocol == UART (2), FIFO enabled, and idle SE before mutation.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace gaokun::bt {

// Verified QUPv3 GENI UART register offsets (qbt_geni_regs.h & qcom_geni_serial.c).
namespace geni_uart {
constexpr uint32_t kForceDefault   = 0x020u;
constexpr uint32_t kOutputCtrl     = 0x024u;
constexpr uint32_t kCgcCtrl        = 0x028u;
constexpr uint32_t kStatus         = 0x040u;
constexpr uint32_t kSerMClkCfg     = 0x048u;
constexpr uint32_t kSerSClkCfg     = 0x04cu;
constexpr uint32_t kIfDisableRo    = 0x064u;
constexpr uint32_t kFwRevRo        = 0x068u;
constexpr uint32_t kClkSel         = 0x07cu;
constexpr uint32_t kLoopback       = 0x22cu;
constexpr uint32_t kByteGran       = 0x254u;
constexpr uint32_t kDmaModeEn      = 0x258u;
constexpr uint32_t kTxTransCfg     = 0x25cu;
constexpr uint32_t kTxPack0        = 0x260u;
constexpr uint32_t kTxPack1        = 0x264u;
constexpr uint32_t kTxWordLen      = 0x268u;
constexpr uint32_t kTxStopBitLen   = 0x26cu;
constexpr uint32_t kTxTransLen     = 0x270u;
constexpr uint32_t kRxTransCfg     = 0x280u;
constexpr uint32_t kRxPack0        = 0x284u;
constexpr uint32_t kRxPack1        = 0x288u;
constexpr uint32_t kRxWordLen      = 0x28cu;
constexpr uint32_t kRxStaleCnt     = 0x294u;
constexpr uint32_t kTxParityCfg    = 0x2a4u;
constexpr uint32_t kRxParityCfg    = 0x2a8u;
constexpr uint32_t kManualRfr      = 0x2acu;
constexpr uint32_t kMCmd0          = 0x600u;
constexpr uint32_t kMCmdCtrl       = 0x604u;
constexpr uint32_t kMIrqStatus     = 0x610u;
constexpr uint32_t kMIrqEn         = 0x614u;
constexpr uint32_t kMIrqClear      = 0x618u;
constexpr uint32_t kSCmd0          = 0x630u;
constexpr uint32_t kSCmdCtrl       = 0x634u;
constexpr uint32_t kSIrqStatus     = 0x640u;
constexpr uint32_t kSIrqEn         = 0x644u;
constexpr uint32_t kSIrqClear      = 0x648u;
constexpr uint32_t kTxFifo0        = 0x700u;
constexpr uint32_t kRxFifo0        = 0x780u;
constexpr uint32_t kTxFifoStatus   = 0x800u;
constexpr uint32_t kRxFifoStatus   = 0x804u;
constexpr uint32_t kTxWatermark    = 0x80cu;
constexpr uint32_t kRxWatermark    = 0x810u;
constexpr uint32_t kRxRfrWatermark = 0x814u;
constexpr uint32_t kSeGsiEventEn   = 0xe18u;
constexpr uint32_t kSeIrqEn        = 0xe1cu;
constexpr uint32_t kSeHwParam0     = 0xe24u;
constexpr uint32_t kSeHwParam1     = 0xe28u;
constexpr uint32_t kSeDmaDebug0    = 0xe40u;

constexpr uint32_t kProtoUart      = 2u;
constexpr uint32_t kFifoIfDisable  = 1u << 0;
constexpr uint32_t kStatusMActive  = 1u << 0;
constexpr uint32_t kStatusSActive  = 1u << 12;
constexpr uint32_t kDmaBusy        = (1u << 0) | (1u << 1);

constexpr uint32_t kCmdStartTx     = 1u << 27; // UART_START_TX
constexpr uint32_t kCmdStartRx     = 1u << 27; // UART_START_READ
constexpr uint32_t kCmdCancel      = 1u << 2;
constexpr uint32_t kCmdAbort       = 1u << 1;

constexpr uint32_t kMIrqCmdDone    = 1u << 0;
constexpr uint32_t kMIrqCancelDone = 1u << 4;
constexpr uint32_t kMIrqAbortDone  = 1u << 5;
constexpr uint32_t kCmdErrors      = (1u << 1) | (1u << 2) | (1u << 3);
constexpr uint32_t kMIrqErrors     = kCmdErrors | (1u << 28) | (1u << 29); // TX FIFO RD/WR

constexpr uint32_t kSIrqCancelDone = 1u << 4;
constexpr uint32_t kSIrqAbortDone  = 1u << 5;
constexpr uint32_t kSIrqRxBreak    = (1u << 9) | (1u << 10) | (1u << 11) | (1u << 12);
constexpr uint32_t kSIrqErrors     = kCmdErrors | kSIrqRxBreak | (1u << 24) | (1u << 25);

constexpr uint32_t kRxFifoLast     = 1u << 31;
constexpr uint32_t kRxFifoWcMask   = 0x1ffffffu;
constexpr uint32_t kTxFifoWcMask   = 0x0fffffffu;

// Manual RFR control (qcom_geni_serial.c / qbt_geni_regs.h).
constexpr uint32_t kRfrDisable     = 0x80000002u; // Deassert RFR (pause peer TX)
constexpr uint32_t kRfrAuto        = 0x00000000u; // Hardware auto-RFR flow control

// Linux geni_se_config_packing(8, 4, false, true, true): two 10-bit
// vectors per register. UART is LSB first and only the fourth byte stops.
constexpr uint32_t packByte(unsigned lane) {
    return ((lane * 8u) << 5) | (7u << 1) | (lane == 3u ? 1u : 0u);
}
constexpr uint32_t kPack4x8Cfg0    = packByte(0) | (packByte(1) << 10);
constexpr uint32_t kPack4x8Cfg1    = packByte(2) | (packByte(3) << 10);
constexpr uint32_t kClkEnableBit   = 1u << 0;
constexpr uint32_t kClkDivShift    = 4u;
constexpr uint32_t kClkDivMask     = 0xfffu;
constexpr uint32_t kUartOversample = 16u;
} // namespace geni_uart

struct GeniUartInfo {
    uint32_t fwRev = 0;
    uint32_t protocol = 0;
    uint32_t ifDisable = 0;
    uint32_t dmaModeEn = 0;
    uint32_t txFifoDepth = 0;
    uint32_t rxFifoDepth = 0;
    uint32_t fifoWidthBits = 0;
};

// Polled FIFO/PIO GENI UART2 transport compatible with Wcn6855BtDriver<UartTransport>.
// Bus requires:
//   uint32_t read(uint32_t off) const;
//   void write(uint32_t off, uint32_t val);
//   void delayUs(unsigned us);
//   bool setRootClock(uint32_t targetBaud, uint32_t &outRootHz);
template <typename Bus>
class GeniUart2Transport {
public:
    // Maximum requested delay in microseconds without FIFO progress.
    explicit GeniUart2Transport(Bus &bus, unsigned pollLimit = 20000u)
        : bus_(bus), pollLimit_(pollLimit) {}

    // Inspect and initialize GENI UART2 strictly in FIFO/PIO mode (no DMA).
    // Returns nullptr on success or a static diagnostic reason string.
    const char *initFifo(uint32_t initialBaud = 115200u) {
        return configureFifo(initialBaud, false, false, false);
    }

    // The board worker holds the SE2 clock across init, optional pad connect,
    // startRx and stopFifo. It must never take over a different transport.
    const char *initFifo(uint32_t initialBaud, bool loopback, bool deferRx = false) {
        return configureFifo(initialBaud, loopback, deferRx, true);
    }

private:
    enum class RxState : uint8_t { Idle, Prepared, Owned };

    bool otherTransport() {
        using namespace geni_uart;
        return bus_.read(kSeGsiEventEn) || (bus_.read(kDmaModeEn) & 1u) ||
               (bus_.read(kSeDmaDebug0) & kDmaBusy);
    }

    const char *configureFifo(uint32_t initialBaud, bool loopback, bool deferRx, bool managed) {
        using namespace geni_uart;
        if (rxState_ != RxState::Idle) return "rx-owned";
        managed_ = managed;
        info_ = {};
        ready_ = false;
        baud_ = clkDiv_ = rxBytes_ = rxErrors_ = 0u;
        if (!initialBaud) return "baud-failed";

        info_.fwRev = bus_.read(kFwRevRo);
        info_.ifDisable = bus_.read(kIfDisableRo);
        info_.dmaModeEn = bus_.read(kDmaModeEn);
        const uint32_t status = bus_.read(kStatus);
        const uint32_t gsi = bus_.read(kSeGsiEventEn);
        const uint32_t dmaDbg = bus_.read(kSeDmaDebug0);
        if (info_.fwRev == UINT32_MAX || info_.ifDisable == UINT32_MAX ||
            info_.dmaModeEn == UINT32_MAX || status == UINT32_MAX ||
            gsi == UINT32_MAX || dmaDbg == UINT32_MAX) {
            return "unclocked";
        }
        info_.protocol = (info_.fwRev >> 8) & 0xffu;
        if (info_.protocol != kProtoUart) return "not-uart";
        if (managed && ((info_.dmaModeEn & 1u) || gsi)) return "other-transport";
        if (info_.ifDisable & kFifoIfDisable) return "fifo-disabled";
        if (dmaDbg & kDmaBusy) return "dma-active";
        if (status & (kStatusMActive | kStatusSActive)) return "se-busy";

        const uint32_t p0 = bus_.read(kSeHwParam0);
        const uint32_t p1 = bus_.read(kSeHwParam1);
        if (p0 == UINT32_MAX || p1 == UINT32_MAX) return "unclocked";
        info_.txFifoDepth = (p0 >> 16) & 0x3fu;
        info_.fifoWidthBits = (p0 >> 24) & 0x3fu;
        info_.rxFifoDepth = (p1 >> 16) & 0x3fu;
        if (info_.txFifoDepth < 4u || info_.rxFifoDepth < 4u ||
            info_.fifoWidthBits != 32u || ((p1 >> 24) & 0x3fu) != 32u) {
            return "bad-fifo";
        }

        if (managed && ((bus_.read(kTxFifoStatus) & kTxFifoWcMask) ||
                        (bus_.read(kRxFifoStatus) & kRxFifoWcMask))) return "fifo-not-empty";
        // Recheck ownership immediately before the first write.
        if (managed && (bus_.read(kSeGsiEventEn) || (bus_.read(kDmaModeEn) & 1u)))
            return "other-transport";
        if ((bus_.read(kStatus) & (kStatusMActive | kStatusSActive)) ||
            (bus_.read(kSeDmaDebug0) & kDmaBusy)) return "busy-before-fifo";
        bus_.write(kSeIrqEn, 0u);
        if (gsi) bus_.write(kSeGsiEventEn, 0u);
        if (info_.dmaModeEn & 1u) bus_.write(kDmaModeEn, info_.dmaModeEn & ~1u);
        if (otherTransport() || (bus_.read(kStatus) & (kStatusMActive | kStatusSActive))) {
            return "fifo-not-idle";
        }

        bus_.write(kForceDefault, 1u);
        bus_.write(kCgcCtrl, bus_.read(kCgcCtrl) | 0x7fu);
        bus_.write(kOutputCtrl, 0x7fu);
        bus_.write(kMIrqEn, 0u);
        bus_.write(kSIrqEn, 0u);
        bus_.write(kMIrqClear, 0xffffffffu);
        bus_.write(kSIrqClear, 0xffffffffu);

        // Configure 8N1 UART with hardware CTS/RTS flow control and 4B FIFO packing.
        bus_.write(kLoopback, loopback ? 3u : 0u);
        bus_.write(kByteGran, 0u);
        bus_.write(kTxTransCfg, loopback ? 2u : 0u); // Ignore CTS only in loopback.
        bus_.write(kTxWordLen, 8u);
        bus_.write(kTxStopBitLen, 0u);        // 1 stop bit
        bus_.write(kTxParityCfg, 0u);
        bus_.write(kTxPack0, kPack4x8Cfg0);
        bus_.write(kTxPack1, kPack4x8Cfg1);

        bus_.write(kRxTransCfg, 0u);
        bus_.write(kRxWordLen, 8u);
        bus_.write(kRxParityCfg, 0u);
        bus_.write(kRxPack0, kPack4x8Cfg0);
        bus_.write(kRxPack1, kPack4x8Cfg1);
        bus_.write(kRxStaleCnt, 16u * 10u);   // 10 bit-times stale flush
        bus_.write(kTxWatermark, 1u);
        bus_.write(kRxWatermark, 1u);
        bus_.write(kRxRfrWatermark, info_.rxFifoDepth > 2u ? info_.rxFifoDepth - 2u : 1u);

        if (!configureClock(initialBaud)) return "baud-failed";

        rxState_ = RxState::Prepared;
        return deferRx ? nullptr : startRx();
    }

public:
    // With external pins, start only after the controller drives TX idle.
    const char *startRx() {
        using namespace geni_uart;
        if (rxState_ != RxState::Prepared) return "rx-busy";
        if (managed_) {
            if (otherTransport() || (bus_.read(kTxFifoStatus) & kTxFifoWcMask) ||
                (bus_.read(kStatus) & (kStatusMActive | kStatusSActive))) return "rx-busy";
            if (rxErrors_ || !checkRxStatus() || (bus_.read(kRxFifoStatus) & kRxFifoWcMask))
                return "pre-rx";
        }
        bus_.write(kManualRfr, kRfrAuto);
        bus_.write(kSCmd0, kCmdStartRx);
        rxState_ = RxState::Owned; // Even on timeout, only stopFifo can release RX.
        if (managed_) {
            unsigned remaining = pollLimit_;
            for (;;) {
                const uint32_t status = bus_.read(kStatus);
                if (status == UINT32_MAX) return "rx-unreadable";
                if (status & kStatusSActive) break;
                if (!checkRxStatus()) return "rx-start-failed";
                if (!waitForFifo(remaining)) return "rx-start-timeout";
            }
        }
        if (!checkRxStatus()) return "rx-start-failed";
        ready_ = true;
        return nullptr;
    }

    // False means the clock must stay on. Never cancel an unowned engine.
    bool stopFifo() {
        using namespace geni_uart;
        ready_ = false;
        if (rxState_ == RxState::Owned) {
            if (otherTransport() || (bus_.read(kStatus) & kStatusMActive)) return false;
            bus_.write(kManualRfr, kRfrDisable);
            for (unsigned phase = 0; phase < 2; ++phase) {
                const uint32_t state = bus_.read(kStatus);
                if ((state & kStatusMActive) || otherTransport()) return false;
                if (!(state & kStatusSActive)) break;
                bus_.write(kSCmdCtrl, phase ? kCmdAbort : kCmdCancel);
                for (unsigned i = 0; i < 500; ++i) {
                    const uint32_t active = bus_.read(kStatus);
                    if (active & kStatusMActive) return false;
                    if (!(active & kStatusSActive)) break;
                    bus_.delayUs(1u);
                }
            }
            if (otherTransport() || (bus_.read(kStatus) & (kStatusMActive | kStatusSActive))) return false;
            bus_.write(kSIrqClear, kSIrqCancelDone | kSIrqAbortDone);
        }
        rxState_ = RxState::Idle;
        rxBytes_ = 0u;
        return true;
    }

    bool setBaud(uint32_t targetBaud) {
        using namespace geni_uart;
        if (!ready_ || targetBaud == 0u || (bus_.read(kStatus) & kStatusMActive)) return false;
        // Pause controller TX via manual RFR before switching clock divider.
        bus_.write(kManualRfr, kRfrDisable);
        const bool ok = configureClock(targetBaud);
        bus_.write(kManualRfr, kRfrAuto);
        return ok;
    }

    // WCN6855 FC48 handoff. Hold RFR until both dividers and the 48-byte
    // flow-control margin have been verified at 3 Mbaud.
    bool changeRate(const uint8_t *cmd, size_t len, void (*pauseMs)(unsigned)) {
        using namespace geni_uart;
        if (!ready_ || !cmd || !len || len > 0xffffffu || !pauseMs ||
            baud_ != 115200u || info_.rxFifoDepth != 32u || !checkRxStatus() || pendingRx() ||
            otherTransport() || (bus_.read(kTxFifoStatus) & kTxFifoWcMask) ||
            bus_.read(kManualRfr) != kRfrAuto || bus_.read(kTxTransCfg) ||
            (bus_.read(kStatus) & (kStatusSActive | kStatusMActive)) != kStatusSActive ||
            bus_.read(kSerMClkCfg) != 0x41u || bus_.read(kSerSClkCfg) != 0x41u) return false;
        bus_.write(kManualRfr, kRfrDisable);
        const uint32_t rfr = bus_.read(kManualRfr);
        bool ok = (rfr == kRfrDisable || rfr == 0x80000000u) &&
                  !pendingRx() && writeBytes(cmd, len);
        if (ok) {
            pauseMs(3);
            ok = checkRxStatus() && !pendingRx() &&
                 (bus_.read(kStatus) & (kStatusMActive | kStatusSActive)) == kStatusSActive &&
                 !(bus_.read(kTxFifoStatus) & kTxFifoWcMask) && configureClock(3000000u) &&
                 bus_.read(kSerMClkCfg) == 0x11u && bus_.read(kSerSClkCfg) == 0x11u;
            if (ok) {
                bus_.write(kRxRfrWatermark, 20u);
                ok = bus_.read(kRxRfrWatermark) == 20u;
            }
        }
        bus_.write(kManualRfr, kRfrAuto);
        // The peer may have switched even if the local change failed.
        if (!ok || bus_.read(kManualRfr) != kRfrAuto || !checkRxStatus()) ready_ = false;
        return ready_;
    }

    bool writeBytes(const uint8_t *data, size_t len) {
        using namespace geni_uart;
        if (!ready_ || !data || len == 0u || len > 0xffffffu || !pollLimit_) return false;
        if (!checkRxStatus()) return false;
        const uint32_t status = bus_.read(kStatus);
        if (managed_ && (status == UINT32_MAX || !(status & kStatusSActive))) ready_ = false;
        if (!ready_ || (status & kStatusMActive)) return false;

        const bool sent = sendFifo(data, len);
        // An ambiguous board write may have delivered a prefix. No replay.
        if (managed_ && !sent) ready_ = false;
        // A secondary fault can latch while waiting for the master's CMD_DONE.
        // Fail the resident write before its caller advances to another byte.
        return sent && (!managed_ || checkRxStatus());
    }

private:
    bool sendFifo(const uint8_t *data, size_t len) {
        using namespace geni_uart;
        bus_.write(kMIrqClear, 0xffffffffu);
        bus_.write(kTxTransLen, static_cast<uint32_t>(len));
        bus_.write(kMCmd0, kCmdStartTx);

        size_t sent = 0u;
        unsigned remaining = pollLimit_;
        for (;;) {
            const uint32_t irq = bus_.read(kMIrqStatus);
            if (irq == UINT32_MAX) return false;
            if (irq & kMIrqErrors) {
                bus_.write(kMIrqClear, irq & kMIrqErrors);
                cancelMaster();
                return false;
            }
            if (irq & kMIrqCmdDone) {
                bus_.write(kMIrqClear, kMIrqCmdDone);
                return sent == len;
            }
            if (sent < len) {
                const uint32_t fifo = bus_.read(kTxFifoStatus);
                if (fifo == UINT32_MAX) return false;
                const uint32_t used = fifo & kTxFifoWcMask;
                if (used > info_.txFifoDepth) {
                    cancelMaster();
                    return false;
                }
                if (used < info_.txFifoDepth) {
                    remaining = pollLimit_;
                    const uint32_t avail = info_.txFifoDepth - used;
                    for (uint32_t w = 0u; w < avail && sent < len; ++w) {
                        uint32_t word = 0u;
                        const size_t chunk = (len - sent < 4u) ? (len - sent) : 4u;
                        for (size_t b = 0u; b < chunk; ++b) {
                            word |= uint32_t(data[sent++]) << (b * 8u);
                        }
                        bus_.write(kTxFifo0, word);
                    }
                    continue;
                }
            }
            if (!waitForFifo(remaining)) {
                cancelMaster();
                return false;
            }
        }
    }

public:
    // Leave faults pending for readBytes, including when a cached tail exists.
    bool pendingRx() {
        using namespace geni_uart;
        return ready_ && (rxBytes_ || (bus_.read(kRxFifoStatus) & kRxFifoWcMask) ||
                          (bus_.read(kSIrqStatus) & kSIrqErrors));
    }

    // Drain at most one FIFO snapshot without waiting. True with zero bytes
    // means idle or no room. On failure discard out and reinitialize the link.
    bool readAvailable(uint8_t *out, size_t len, size_t &count) {
        using namespace geni_uart;
        count = 0;
        if (!ready_ || (!out && len)) return false;
        if (!len) return true;
        // A line error can latch between two calls sharing a cached word.
        if (!checkRxStatus()) return false;
        size_t got = 0u;
        // An H4 indicator, header and body may share a FIFO word. Keep only
        // its unread suffix, even across arbitrarily many unaligned reads.
        auto deliver = [&] {
            while (rxBytes_ && got < len) {
                out[got++] = static_cast<uint8_t>(rxWord_);
                rxWord_ >>= 8;
                --rxBytes_;
            }
        };
        deliver();
        if (got < len) {
            const uint32_t rxStat = bus_.read(kRxFifoStatus);
            const uint32_t wc = rxStat & kRxFifoWcMask;
            const uint32_t lastValid = (rxStat & kRxFifoLast) ? (rxStat >> 28) & 7u : 0u;
            if (wc > info_.rxFifoDepth || (wc && lastValid > 4u)) {
                ready_ = false;
                return false;
            }
            for (uint32_t w = 0u; w < wc && got < len; ++w) {
                rxWord_ = bus_.read(kRxFifo0);
                rxBytes_ = (w + 1u == wc && lastValid) ? lastValid : 4u;
                deliver();
            }
            // Overflow or a line error can latch while draining the last word.
            if (wc && !checkRxStatus()) return false;
        }
        count = got;
        return true;
    }

    // Bootstrap needs exact reads. A partial timeout loses framing.
    bool readBytes(uint8_t *out, size_t len) {
        if (!out || !len) return false;
        size_t got = 0;
        unsigned remaining = pollLimit_;
        while (got < len) {
            size_t n;
            if (!readAvailable(out + got, len - got, n)) return false;
            if (n) {
                got += n;
                remaining = pollLimit_;
            } else if (!waitForFifo(remaining)) {
                if (got) ready_ = false;
                return false;
            }
        }
        return true;
    }

    const GeniUartInfo &info() const { return info_; }
    uint32_t baud() const { return baud_; }
    uint32_t clkDiv() const { return clkDiv_; }
    uint32_t rxErrors() const { return rxErrors_; }
    bool ready() const { return ready_; }

private:
    bool checkRxStatus() {
        using namespace geni_uart;
        const uint32_t irq = bus_.read(kSIrqStatus);
        if (!(irq & kSIrqErrors)) return true;
        rxErrors_ |= irq;
        if (irq != UINT32_MAX) bus_.write(kSIrqClear, irq & kSIrqErrors);
        ready_ = false;
        return false;
    }

    // qcom_geni_serial_poll_bitfield uses 10 us polls. Check once more at
    // the deadline, including when the caller supplied a shorter interval.
    bool waitForFifo(unsigned &remaining) {
        if (!remaining) return false;
        const unsigned step = remaining < 10u ? remaining : 10u;
        bus_.delayUs(step);
        remaining -= step;
        return true;
    }

    bool configureClock(uint32_t targetBaud) {
        using namespace geni_uart;
        uint32_t rootHz = 0u;
        if (!bus_.setRootClock(targetBaud, rootHz)) return false;
        const uint64_t denom = uint64_t(targetBaud) * kUartOversample;
        if (!denom || rootHz < denom || rootHz % denom || rootHz / denom > kClkDivMask) {
            ready_ = false; // The bus may have already changed the root clock.
            return false;
        }
        const uint32_t div = static_cast<uint32_t>(rootHz / denom);
        const uint32_t cfg = ((div & kClkDivMask) << kClkDivShift) | kClkEnableBit;
        bus_.write(kClkSel, 0u);
        bus_.write(kSerMClkCfg, cfg);
        bus_.write(kSerSClkCfg, cfg);
        baud_ = targetBaud;
        clkDiv_ = div;
        return true;
    }

    void cancelMaster() {
        using namespace geni_uart;
        const uint32_t status = bus_.read(kStatus);
        if (status == UINT32_MAX || !(status & kStatusMActive)) return;
        bus_.write(kMCmdCtrl, kCmdCancel);
        for (unsigned i = 0u; i < 64u; ++i) {
            if (bus_.read(kMIrqStatus) & kMIrqCancelDone) break;
            bus_.delayUs(1u);
        }
        const uint32_t afterCancel = bus_.read(kStatus);
        if (afterCancel == UINT32_MAX) return;
        if (afterCancel & kStatusMActive) {
            bus_.write(kMCmdCtrl, kCmdAbort);
            for (unsigned i = 0u; i < 64u; ++i) {
                if (bus_.read(kMIrqStatus) & kMIrqAbortDone) break;
                bus_.delayUs(1u);
            }
        }
        bus_.write(kMIrqClear, 0xffffffffu);
    }

    Bus &bus_;
    unsigned pollLimit_;
    GeniUartInfo info_{};
    uint32_t baud_ = 0u;
    uint32_t clkDiv_ = 0u;
    bool ready_ = false;
    bool managed_ = false;
    RxState rxState_ = RxState::Idle;
    uint32_t rxErrors_ = 0u;
    uint32_t rxWord_ = 0u;
    uint32_t rxBytes_ = 0u;
};

} // namespace gaokun::bt
