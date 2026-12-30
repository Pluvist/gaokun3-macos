// SPDX-License-Identifier: BSD-2-Clause-Patent
// Synthetic PIO bus only. The production UART handles all FIFO packing.
#pragma once
#include "GaokunGeniUart.h"
#include <cassert>
#include <cstdio>
#include <vector>

namespace rbt {
using namespace gaokun::bt;
using namespace gaokun::bt::geni_uart;
using Bytes = std::vector<uint8_t>;

struct Bus {
    Bytes rx, tx;
    size_t head = 0;
    unsigned fifoReads = 0, polls = 0, us = 0, starts = 0;
    uint32_t rxError = 0, left = 0, txLen = 0;
    bool faultOnPop = false, stall = false;
    bool setRootClock(uint32_t baud, uint32_t &hz) {
        hz = 7372800;
        return baud == 115200;
    }
    void delayUs(unsigned t) { us += t; }
    uint32_t read(uint32_t reg) {
        switch (reg) {
        case kFwRevRo: return kProtoUart << 8;
        case kSeHwParam0: case kSeHwParam1: return (32u << 24) | (16u << 16);
        case kMIrqStatus: return left || stall ? 0 : kMIrqCmdDone;
        case kSIrqStatus: return rxError;
        case kRxFifoStatus: {
            ++polls;
            const size_t n = rx.size() - head;
            if (n > 64) return 16; // continuous input replenishes the 16-word FIFO
            return kRxFifoLast | (uint32_t(n % 4) << 28) | uint32_t((n + 3) / 4);
        }
        case kRxFifo0: {
            ++fifoReads;
            assert(head < rx.size());
            if (faultOnPop) rxError = 1u << 25;
            uint32_t word = 0;
            for (unsigned i = 0; i < 4; ++i)
                word |= uint32_t(head == rx.size() ? 0xfd : rx[head++]) << (8 * i);
            return word;
        }
        default: return 0;
        }
    }
    void write(uint32_t reg, uint32_t word) {
        if (reg == kSIrqClear) rxError &= ~word;
        if (reg == kTxTransLen) txLen = word;
        if (reg == kMCmd0) { ++starts; left = txLen; }
        if (reg == kTxFifo0) {
            assert(left);
            for (unsigned i = 0; i < 4 && left; ++i, --left)
                tx.push_back(uint8_t(word >> (8 * i)));
        }
    }
};
using Uart = GeniUart2Transport<Bus>;
} // namespace rbt
