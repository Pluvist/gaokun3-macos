// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace gkpen {

// HX83121A slave on SPI20. One complete RX transfer, including the three
// opaque bus bytes. All offsets and lengths are in bytes from RX byte 0.
// See EGoTouchRev 6365e32, linux_port_status.md 3.2, HimaxChipFrame.cpp,
// FrameLayout.h and Hpp3Runtime.hpp. Keep the input alive and unchanged
// while using either grid. Signal denotes raw data, not a solved position.
struct PenWire {
    static constexpr size_t frameBytes = 339;
    static constexpr unsigned gridSide = 9;
    enum class Status : uint8_t {
        BadInput, BadMarker, BusFiller, BadChecksum, NoPen, Signal
    };

    struct Grid {
        bool available() const noexcept { return block != nullptr; }

        // Raw LE16 window center words, never pixel coordinates or validated
        // array indices. The low bytes together encode the absent sentinel.
        uint16_t anchorRow() const noexcept { return block ? word(block) : 0xff; }
        uint16_t anchorCol() const noexcept { return block ? word(block + 2) : 0xff; }

        // Zero-based indices within the window, in wire order.
        bool sample(size_t row, size_t col, int16_t &out) const noexcept {
            out = 0;
            if (!block || row >= gridSide || col >= gridSide) return false;
            const int raw = word(block + 4 + 2 * (row * gridSide + col));
            out = static_cast<int16_t>(raw >= 0x8000 ? raw - 0x10000 : raw);
            return true;
        }

    private:
        friend struct PenWire;
        const uint8_t *block = nullptr;
    };

    Status status = Status::BadInput;
    Grid tx1{}, tx2{};

    static PenWire parse(const uint8_t *rx, size_t length) noexcept {
        if (!rx || length != frameBytes) return {};
        // An unresponsive bus may also have overwritten the marker.
        if (rx[5] == 0xec) {
            size_t i = 6;
            while (i < frameBytes && rx[i] == 0xec) ++i;
            if (i == frameBytes) return {Status::BusFiller};
        }
        if (rx[3] != 0x5a || rx[4] != 0xa5) return {Status::BadMarker};

        // 167 unaligned LE16 words including the compensation at [5,6].
        // Preserve the full sum to distinguish silence from a nonzero
        // multiple of 65536. A zero compensation alone is inconclusive.
        uint32_t sum = 0;
        for (size_t i = 5; i < frameBytes; i += 2) sum += word(rx + i);
        if (sum & 0xffffu) return {Status::BadChecksum};
        if (!sum || absent(rx + headerBytes)) return {Status::NoPen};

        // TX2 may contain stale data when TX1 is absent.
        PenWire result{Status::Signal};
        result.tx1.block = rx + headerBytes;
        const uint8_t *second = rx + headerBytes + blockBytes;
        if (!absent(second)) result.tx2.block = second;
        return result;
    }

private:
    static constexpr size_t headerBytes = 7;
    static constexpr size_t blockBytes = 4 + 2 * gridSide * gridSide;
    static_assert(headerBytes + 2 * blockBytes == frameBytes);

    static uint16_t word(const uint8_t *p) noexcept {
        return static_cast<uint16_t>(p[0] | (p[1] << 8));
    }
    static bool absent(const uint8_t *p) noexcept {
        return p[0] == 0xff && p[2] == 0xff;
    }
};

} // namespace gkpen
