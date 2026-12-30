// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host-only WCN6855 UART2 fixture. No hardware, clocks or firmware required.
#include <assert.h>
#include <initializer_list>
#include <stdio.h>
#include <string.h>

#include "GaokunBtQca.h"
#include "GaokunGeniUart.h"

namespace {
using namespace gaokun::bt;
using namespace gaokun::bt::geni_uart;

// Two 16-word FIFOs, 8N1 wire timing, W1C interrupts and a virtual clock.
struct Bus {
    uint32_t reg[0x1000 / 4]{};
    unsigned now = 0, baud = 0, writes = 0;
    unsigned rxPolls = 0, rxStart = 0, rxLen = 0, rxPos = 0;
    unsigned split = 0, faultAt = 0;
    unsigned txStart = 0, txPos = 0, cancels = 0, aborts = 0;
    bool failRxStart = false, roundRate = false;
    bool stalled = false, ignoreCancel = false, txError = false;
    uint8_t rx[260]{}, tx[260]{};

    Bus() {
        reg[kFwRevRo / 4] = 0x0201u;
        reg[kSeHwParam0 / 4] = reg[kSeHwParam1 / 4] = 0x20100000u;
    }

    bool setRootClock(uint32_t rate, uint32_t &hz) {
        // gcc-sc8280xp.c: wrap0_s2 uses the wrap0_s0 frequency table.
        if (rate != 115200 && rate != 3000000) return false;
        hz = rate == 115200 ? 7372800 : 48000000;
        if (roundRate) hz = 64000000;
        baud = rate;
        return true;
    }

    unsigned onWire(unsigned start) const {
        return now > start ? unsigned(uint64_t(now - start) * baud / 10000000u) : 0u;
    }

    void delayUs(unsigned us) {
        assert(us && us <= 10u);
        now += us;
        if ((reg[kStatus / 4] & kStatusMActive) && !stalled &&
            onWire(txStart) >= reg[kTxTransLen / 4]) {
            assert(txPos == reg[kTxTransLen / 4]);
            reg[kStatus / 4] &= ~kStatusMActive;
            reg[kMIrqStatus / 4] |= kMIrqCmdDone;
        }
    }

    uint32_t read(uint32_t off) {
        if (off == kTxFifoStatus) {
            return (txPos + 3) / 4 - (stalled ? 0 : onWire(txStart) / 4);
        }
        if (off == kRxFifoStatus) {
            ++rxPolls;
            if (reg[off / 4]) return reg[off / 4]; // injected malformed status
            unsigned arrived = onWire(rxStart);
            if (split && arrived >= split) {
                // 200 us gap at 115200 baud, longer than the stale timeout.
                arrived = onWire(rxStart + 200);
                if (arrived < split) return 0;
            }
            assert(arrived >= rxPos);
            // A stale flush can terminate a partial FIFO word mid-event.
            if (rxPos < split && arrived >= split)
                return 0x80000000u | ((split & 3u) << 28) | ((split - rxPos + 3) / 4);
            if (arrived < rxLen) return (arrived - rxPos) / 4;
            const unsigned left = rxLen - rxPos;
            return 0x80000000u | ((left & 3u) << 28) | ((left + 3) / 4);
        }
        if (off == kRxFifo0) {
            assert(rxPos < rxLen);
            uint32_t word = 0;
            const unsigned end = rxPos < split ? split : rxLen;
            for (unsigned i = 0; i < 4; ++i)
                word |= uint32_t(rxPos < end ? rx[rxPos++] : 0xeeu) << (i * 8);
            if (rxPos == faultAt) reg[kSIrqStatus / 4] |= 1u << 25;
            return word;
        }
        return reg[off / 4];
    }

    void write(uint32_t off, uint32_t value) {
        ++writes;
        assert(off < 0xc00 || (off == kSeIrqEn && !value) || (off == kSeGsiEventEn && !value));
        if (off == kMIrqClear) reg[kMIrqStatus / 4] &= ~value;
        if (off == kSIrqClear) reg[kSIrqStatus / 4] &= ~value;
        if (off == kSCmd0) {
            if (failRxStart) reg[kSIrqStatus / 4] |= 1u << 3;
            else reg[kStatus / 4] |= kStatusSActive;
        }
        if (off == kMCmd0) {
            assert(!(reg[kStatus / 4] & kStatusMActive));
            reg[kStatus / 4] |= kStatusMActive;
            if (txError) reg[kMIrqStatus / 4] |= 1u << 29;
            txStart = now;
            txPos = 0;
        }
        if (off == kTxFifo0) {
            assert(read(kTxFifoStatus) < 16 && txPos < reg[kTxTransLen / 4]);
            for (unsigned i = 0; i < 4 && txPos < reg[kTxTransLen / 4]; ++i)
                tx[txPos++] = uint8_t(value >> (i * 8));
        }
        if (off == kMCmdCtrl) {
            if (value == kCmdCancel) ++cancels;
            if (value == kCmdAbort) ++aborts;
            if (value != kCmdCancel || !ignoreCancel) {
                reg[kMIrqStatus / 4] |= value == kCmdCancel ? kMIrqCancelDone : kMIrqAbortDone;
                reg[kStatus / 4] &= ~kStatusMActive;
            }
        }
        reg[off / 4] = value;
    }
};
using Uart = GeniUart2Transport<Bus>;

void checkSetupAndHci() {
    Bus b;
    Uart uart(b);
    assert(!uart.initFifo());
    assert(uart.clkDiv() == 4 && b.read(kSerMClkCfg) == 0x41 && b.read(kSerSClkCfg) == 0x41);
    assert(b.read(0x260) == 0x4380e && b.read(0x264) == 0xc3e0e);
    assert(b.read(0x284) == 0x4380e && b.read(0x288) == 0xc3e0e);
    assert(b.read(kByteGran) == 0 && b.read(kRxRfrWatermark) == 14);
    const uint8_t cmd[] = {0x01, 0x03, 0x0c, 0};
    const uint8_t reply[] = {0x04, 0x0e, 4, 1, 0x03, 0x0c, 0};
    b.rxStart = 500;
    b.rxLen = sizeof(reply);
    memcpy(b.rx, reply, sizeof(reply));
    Wcn6855BtDriver<Uart> driver(uart);
    assert(driver.hciReset() == BtStatus::Ok);
    assert(b.txPos == sizeof(cmd) && !memcmp(b.tx, cmd, sizeof(cmd)));
    assert(b.rxPos == sizeof(reply) && !b.cancels);
    assert(uart.setBaud(3000000) && uart.clkDiv() == 1 && b.read(kManualRfr) == kRfrAuto);
}

void checkSplitReads() {
    for (unsigned tail = 0; tail < 4; ++tail) {
        Bus b;
        Uart uart(b, 23);
        assert(!uart.initFifo());
        b.rxLen = 60 + tail;
        for (unsigned i = 0; i < b.rxLen; ++i) b.rx[i] = uint8_t(i * 37 + 11);
        b.now = 6000; // already in the FIFO
        uint8_t got[64]{};
        assert(uart.readBytes(got, 1));
        for (unsigned pos = 1; pos < b.rxLen; pos += 4)
            assert(uart.readBytes(got + pos, b.rxLen - pos < 4 ? b.rxLen - pos : 4));
        assert(!memcmp(got, b.rx, b.rxLen) && b.now == 6000);
        assert(!uart.readBytes(got, 1) && b.now == 6023); // no tail padding
    }
}

void checkHciFragments() {
    const uint8_t reset[] = {0x04, 0x0e, 4, 1, 0x03, 0x0c, 0};
    for (unsigned split = 1; split < sizeof(reset); ++split) {
        Bus b;
        Uart uart(b);
        assert(!uart.initFifo());
        b.split = split;
        b.rxStart = 500;
        b.rxLen = sizeof(reset);
        memcpy(b.rx, reset, sizeof(reset));
        Wcn6855BtDriver<Uart> hci(uart);
        assert(hci.hciReset() == BtStatus::Ok && b.rxPos == sizeof(reset));
    }
    for (unsigned len = 0; len <= sizeof(reset); ++len) {
        Bus b;
        Uart uart(b, 1000);
        assert(!uart.initFifo());
        b.rxStart = 500;
        b.rxLen = len;
        memcpy(b.rx, reset, len);
        // Even a syntactically valid final word is suspect if RX overran
        // between the IRQ snapshot and the FIFO read.
        if (len == sizeof(reset)) b.faultAt = len;
        Wcn6855BtDriver<Uart> hci(uart);
        assert(hci.hciReset() == BtStatus::UartError);
        assert(b.rxPos == len);
        if (b.faultAt) assert(!uart.ready() && !b.read(kSIrqStatus));
        if (len == 0) assert(uart.ready()); // no partial read on idle timeout
        if (len == 2 || len > 3) assert(!uart.ready()); // partial header or body
    }
}

void checkWireAndIdle() {
    Bus b;
    Uart uart(b);
    assert(!uart.initFifo());
    uint8_t packet[249]{}; // H4 + header + 2-byte prefix + 243-byte segment
    for (unsigned i = 0; i < sizeof(packet); ++i) b.rx[i] = uint8_t(i ^ 0xa5u);
    b.rxLen = sizeof(packet);
    assert(uart.readBytes(packet, sizeof(packet)) && !memcmp(packet, b.rx, sizeof(packet)));
    assert(b.now >= 21615 && b.now < 21625); // longer than the 20 ms idle timeout
    const unsigned before = b.now;
    assert(uart.writeBytes(packet, sizeof(packet)) && !memcmp(packet, b.tx, sizeof(packet)));
    assert(b.now - before >= 21615 && b.now - before < 21625);
    b.rxPolls = 0;
    const unsigned idle = b.now;
    assert(!uart.readBytes(packet, 1));
    assert(b.now == idle + 20000 && b.rxPolls <= 2001);
    assert(uart.setBaud(3000000));
    const unsigned fast = b.now;
    assert(uart.writeBytes(packet, sizeof(packet)) && !memcmp(packet, b.tx, sizeof(packet)));
    assert(b.now == fast + 830 && b.txPos == sizeof(packet));
    printf("QCA UART: 249 bytes each way, %u polls for 20 ms idle\n", b.rxPolls);
}

void checkFaults() {
    Bus b;
    Uart uart(b, 23);
    b.reg[kDmaModeEn / 4] = UINT32_MAX;
    assert(uart.initFifo() && !b.writes);
    b.reg[kDmaModeEn / 4] = 0;
    b.reg[kSeHwParam1 / 4] = 0x10100000;
    assert(uart.initFifo() && !b.writes);
    b.reg[kSeHwParam1 / 4] = 0x20100000;
    b.reg[kStatus / 4] = kStatusSActive;
    assert(uart.initFifo() && !b.writes);
    b.reg[kStatus / 4] = 0;
    assert(!uart.initFifo());
    uint8_t x = 1;
    const uint32_t badStatus[] = {0, 17, 0xd0000001u, UINT32_MAX};
    for (uint32_t status : badStatus) {
        Bus bad;
        Uart rx(bad);
        assert(!rx.initFifo());
        bad.reg[kRxFifoStatus / 4] = status;
        if (!status) bad.reg[kSIrqStatus / 4] = 1u << 25;
        assert(!rx.readBytes(&x, 1) && !bad.rxPos && !rx.ready());
        assert(!bad.read(kSIrqStatus) && !rx.writeBytes(&x, 1));
    }
    b.stalled = b.ignoreCancel = true;
    assert(!uart.writeBytes(&x, 1) && b.now == 23 + 64);
    assert(b.cancels == 1 && b.aborts == 1 && b.read(kStatus) == kStatusSActive);
    b.stalled = false;
    assert(uart.setBaud(3000000) && uart.writeBytes(&x, 1));
    b.ignoreCancel = false;
    b.txError = true;
    assert(!uart.writeBytes(&x, 1) && !b.txPos && b.cancels == 2 && b.aborts == 1);
}
} // namespace

int main() {
    checkSetupAndHci();
    checkHciFragments();
    checkSplitReads();
    checkWireAndIdle();
    checkFaults();
    for (bool badRx : {true, false}) {
        Bus b;
        b.failRxStart = badRx;
        Uart u(b, 23);
        assert(bool(u.initFifo()) == badRx);
        b.roundRate = !badRx;
        assert(!u.setBaud(3000000));
        const uint8_t x = 1;
        assert(!u.writeBytes(&x, 1) && b.txPos == 0);
    }
}
