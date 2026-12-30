// SPDX-License-Identifier: BSD-2-Clause-Patent
// clang++ -std=c++17 -O2 -Iboard/gaokun3/native tests/tspi_fifo_host.cpp
#ifdef NDEBUG
#error "This fixture requires assertions"
#endif
#include <assert.h>
#include <initializer_list>
#include <stdio.h>
#include <string.h>
#include "GaokunGeniSpi.h"

namespace {
using namespace GaokunGeniSpi;
constexpr unsigned frame = 5135; // 3 command bytes plus the master stream
constexpr uint8_t guard = 0xcd;
uint8_t payload(unsigned i) { return uint8_t(i * 37u + 17u); }

// Advance the wire only at IRQ reads. TX status reads never drive the model.
// In particular DONE may race the last drain, just as it can on the device.
struct Se {
    Info info{};
    TransferStats stats{};
    uint8_t tx[frame + 2], rx[frame + 2];
    unsigned txLen = 0, rxLen = 0, sent = 0, shifted = 0, queued = 0, received = 0;
    unsigned txReads = 0, rxReads = 0, statusReads = 0, writes = 0, commands = 0;
    unsigned irq = 0, ticks = 0, delay = 0, cancels = 0, aborts = 0, fifoReads = 0;
    unsigned cadence = 1, burst = 1, cut = 0, staleRx = 0, staleTx = 0;
    unsigned busy = 0, busyAtDone = 0, badLast = 0, extraWords = 0, earlyWords = 0, lateWords = 0;
    bool running = false, stuck = false, fail = false, ignoreCancel = false;
    bool fragment = false, done = false, deferDone = false;
    Se(unsigned txDepth = 16, unsigned rxDepth = 16) {
        info.txFifoDepth = txDepth;
        info.rxFifoDepth = rxDepth;
        info.fifoWidthBits = 32;
        memset(rx, guard, sizeof(rx));
        for (unsigned i = 0; i < sizeof(tx); ++i) tx[i] = uint8_t(i * 73u);
    }
    uint32_t read(uint32_t reg) {
        switch (reg) {
        case kGeniStatus:
            ++statusReads;
            return busy | (done ? busyAtDone : 0u) | (running ? kStatusMActive : 0u);
        case kGeniTxFifoStatus:
            ++txReads;
            return staleTx + (sent - shifted + 3) / 4;
        case kGeniRxFifoStatus: {
            ++rxReads;
            if (running && earlyWords) return earlyWords;
            const unsigned avail = queued - received;
            unsigned stat = staleRx + (avail + 3) / 4;
            if (done && avail) {
                stat += extraWords;
                stat |= kRxFifoLast | ((badLast ? badLast : (avail & 3)) << 28);
            }
            return stat;
        }
        case kGeniRxFifo0: {
            ++fifoReads;
            if (staleRx) { --staleRx; return 0xfeedface; }
            assert(received < queued);
            unsigned word = 0;
            for (unsigned i = 0; i < 4 && received < queued; ++i)
                word |= uint32_t(payload(received++)) << (8 * i);
            return word;
        }
        case kGeniMIrqStatus:
            if (!running || stuck) return irq;
            if (fail) return 1u << 24;
            if (done) {
                // All expected data was visible on the prior poll. An
                // unexpected word can now race the completion indication.
                assert(deferDone && received == rxLen);
                ++ticks;
                staleRx = lateWords;
                running = false;
                return irq = kMIrqCmdDone;
            }
            if (++ticks % cadence) return 0;
            for (unsigned w = 0; w < burst; ++w) {
                const unsigned end = txLen ? sent : rxLen;
                if (shifted == end) break;
                shifted += end - shifted < 4 ? end - shifted : 4;
                if (rxLen) {
                    queued = shifted < rxLen - cut ? shifted : rxLen - cut;
                    assert(queued - received <= info.rxFifoDepth * 4);
                }
                if (shifted == (txLen ? txLen : rxLen)) {
                    done = true;
                    if (deferDone) return 0;
                    running = false;
                    irq = kMIrqCmdDone;
                    break;
                }
            }
            return irq;
        default: assert(false); return 0;
        }
    }
    void write(uint32_t reg, uint32_t value) {
        ++writes;
        switch (reg) {
        case kGeniMIrqClear:
            irq &= ~value;
            break;
        case kSpiTxTransLen:
            assert(writes == 2 && !running);
            txLen = value;
            break;
        case kSpiRxTransLen:
            assert(writes == (txLen ? 3u : 2u) && !running);
            rxLen = value;
            break;
        case kGeniMCmd0: {
            const unsigned op = txLen ? (rxLen ? kCmdTxRx : kCmdTxOnly) : kCmdRxOnly;
            assert(value == ((op << kCmdOpcodeShift) | (fragment ? kCmdParamFragment : 0)));
            assert(!running && !commands && !irq);
            ++commands;
            running = true;
            break;
        }
        case kGeniTxFifo0:
            assert(running && sent < txLen && sent - shifted < info.txFifoDepth * 4);
            for (unsigned i = 0; i < 4; ++i) {
                const unsigned byte = sent < txLen ? tx[++sent] : 0u;
                assert(uint8_t(value >> (8 * i)) == byte);
            }
            if (rxLen) assert(sent - received <= (info.rxFifoDepth - 2) * 4);
            break;
        case kGeniMCmdCtrl:
            if (value == kCmdCancel) {
                ++cancels;
                if (ignoreCancel) break;
                irq = kMIrqCancelDone;
            } else {
                assert(value == kCmdAbort && cancels == 1);
                ++aborts;
                irq = kMIrqAbortDone;
            }
            running = false;
            // Model data arriving between the last poll and cancellation.
            staleRx = 3;
            break;
        default: assert(false);
        }
    }
    void delayUs(unsigned us) { assert(us == 1); delay += us; }
    const char *run(unsigned len = frame, unsigned polls = 50000, bool send = true, bool recv = true) {
        assert(len <= frame);
        const char *err = transferFifo(*this, info, send ? tx + 1 : nullptr,
                                      recv ? rx + 1 : nullptr, len, fragment, polls, stats);
        assert(rx[0] == guard && rx[len + 1] == guard);
        return err;
    }
    void success(unsigned len, bool send = true, bool recv = true) {
        assert(!run(len, 50000, send, recv));
        assert(done && !irq && !running && commands == 1 && statusReads == 2);
        assert(!cancels && !aborts && !stats.cancelled && stats.polls == ticks);
        assert(stats.txBytes == (send ? len : 0u) && stats.rxBytes == (recv ? len : 0u));
        for (unsigned i = 0; i < len; ++i) assert(rx[i + 1] == (recv ? payload(i) : guard));
    }
};

void counts() {
    for (unsigned cadence : {1u, 3u}) {
        Se se;
        se.cadence = cadence;
        se.success(frame);
        printf("5135 B, 1 word/%u polls: polls=%u tx-status=%u rx-status=%u delays=%u writes=%u\n",
               cadence, se.stats.polls, se.txReads, se.rxReads, se.delay, se.writes);
    }
    // Count traffic for one second's worth of frames, without simulating
    // wall-clock time. Alternate fast and delayed RX and asymmetric bursts.
    for (unsigned frames : {60u, 120u}) {
        unsigned reads = 0, writes = 0, waits = 0;
        for (unsigned i = 0; i < frames; ++i) {
            Se se;
            se.cadence = 1 + i % 3;
            se.burst = 1 + i % 4;
            se.success(frame);
            reads += se.statusReads + se.txReads + se.rxReads + se.fifoReads + se.ticks;
            writes += se.writes;
            waits += se.delay;
        }
        printf("%u frames: reads=%u writes=%u delays=%u\n", frames, reads, writes, waits);
    }
}

// A malformed LAST must fail this transfer without losing the next scan.
bool malformedTail() {
    for (unsigned valid : {4u, 5u, 7u}) {
        for (unsigned busy : {0u, kStatusMActive, kStatusSActive}) {
            Se bad;
            bad.badLast = valid; // 5135 bytes end with exactly three valid bytes.
            bad.busyAtDone = busy;
            const char *err = bad.run();
            assert(err && !strcmp(err, "bad-rx") && !bad.cancels && !bad.irq);
            assert(bad.stats.rxBytes == frame - 3 && bad.rx[frame - 2] == guard);
            const unsigned residual = (bad.queued - bad.received + 3) / 4;
            if (busy) {
                assert(residual == 1); // Never drain a live engine.
                continue;
            }
            Se next;
            next.staleRx = residual;
            if (residual) {
                const char *retry = next.run();
                fprintf(stderr, "bad-rx LAST_VALID=%u, residual=%u, next=%s, commands=%u\n",
                        valid, residual, retry ? retry : "ok", next.commands);
                return false;
            }
            next.success(frame);
        }
    }
    return true;
}

void faults() {
    Se delayed;
    delayed.deferDone = true;
    delayed.success(frame);
    Se late;
    late.deferDone = true;
    late.lateWords = 1;
    const char *err = late.run();
    assert(err && !strcmp(err, "bad-rx") && !late.staleRx && !late.cancels);
    assert(!late.irq && late.fifoReads == (frame + 3) / 4 + 1);
    for (unsigned mask : {kStatusMActive, kStatusSActive, UINT32_MAX}) {
        Se occupied;
        occupied.deferDone = true;
        occupied.busyAtDone = mask;
        occupied.lateWords = 1;
        assert(occupied.run(7) && occupied.stats.lastStatus == mask);
        assert(occupied.fifoReads == 2 && occupied.staleRx == 1 && !occupied.cancels);
    }
    Se stale;
    stale.staleRx = 2;
    assert(stale.run(8) && !stale.writes && !stale.staleRx && !stale.stats.rxBytes);
    for (auto b : stale.rx) assert(b == guard);
    stale.statusReads = 0;
    stale.success(8);

    Se leftover;
    leftover.staleTx = 1;
    assert(leftover.run(8) && !leftover.writes && !leftover.fifoReads);
    Se impossible;
    impossible.staleRx = 17;
    assert(impossible.run() && !impossible.writes && !impossible.fifoReads);
    Se unsolicited;
    unsolicited.earlyWords = 1;
    assert(!strcmp(unsolicited.run(), "bad-rx"));
    assert(!unsolicited.sent && !unsolicited.stats.rxBytes && unsolicited.cancels == 1);
    Se noBudget;
    assert(noBudget.run(4, 0) && !noBudget.writes && !noBudget.statusReads);
    for (unsigned mask : {kStatusMActive, kStatusSActive, UINT32_MAX}) {
        Se busy;
        busy.busy = mask;
        assert(busy.run() && busy.statusReads == 1 && !busy.writes && !busy.rxReads && !busy.txReads);
    }
    Se partial;
    partial.cut = 1;
    assert(!strcmp(partial.run(), "short-xfer"));
    assert(partial.stats.rxBytes == frame - 1 && partial.rx[frame] == guard && !partial.cancels);
    Se overflow;
    overflow.extraWords = 1;
    assert(overflow.run(7) && overflow.stats.rxBytes < 7);
    Se malformed;
    malformed.badLast = 5;
    assert(malformed.run(7) && malformed.stats.rxBytes < 7);
    Se fault;
    fault.fail = true;
    assert(!strcmp(fault.run(), "geni-err"));
    assert(fault.stats.cancelled && fault.cancels == 1 && !fault.aborts && !fault.staleRx);
    for (bool abort : {false, true}) {
        Se timeout;
        timeout.stuck = true;
        timeout.ignoreCancel = abort;
        assert(!strcmp(timeout.run(frame, 9), "timeout"));
        assert(timeout.stats.cancelled && timeout.stats.polls == 9 && timeout.cancels == 1);
        assert(timeout.aborts == unsigned(abort) && timeout.delay == (abort ? 72u : 8u));
        assert(!timeout.staleRx && !timeout.irq && timeout.fifoReads == 3);
    }
}
} // namespace

int main(int argc, char **argv) {
    counts();
    if (argc == 2 && !strcmp(argv[1], "--counts")) return 0;
    if (!malformedTail()) return 1;
    faults();
    for (unsigned depth : {4u, 8u, 16u, 32u}) {
        for (unsigned n : {1u, 2u, 3u, 4u, 5u, 7u, 8u, 12u, 339u, 1024u, 5132u, frame}) {
            Se se(depth, 20);
            se.burst = 3;
            se.fragment = true;
            se.success(n);
            Se txOnly(depth);
            txOnly.success(n, true, false);
            Se rxOnly(16, depth);
            rxOnly.success(n, false, true);
        }
    }
    Se longRead;
    longRead.cadence = 3;
    longRead.success(frame);
    assert(longRead.txReads < 650 && longRead.stats.polls == 3852);
    puts("PASS tspi_fifo_host");
}
