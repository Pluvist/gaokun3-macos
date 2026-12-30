// SPDX-License-Identifier: BSD-2-Clause-Patent
// clang++ -std=c++17 tests/pframe_host.cpp -o pframe_host
// Synthetic RX transfers. No device captures or SPI controller required.
#include "../board/gaokun3/native/GaokunPenWire.h"
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <string.h>

namespace {
using gkpen::PenWire;
using Status = PenWire::Status;
static_assert(PenWire::frameBytes == 339 && PenWire::gridSide == 9);
using Transfer = uint8_t[339];

void put(uint8_t *p, uint16_t value) {
    p[0] = static_cast<uint8_t>(value);
    p[1] = static_cast<uint8_t>(value >> 8);
}

void compensate(Transfer &rx) {
    unsigned fix = 0;
    for (int i = 337; i >= 7; i -= 2) fix -= rx[i] + 256u * rx[i + 1];
    put(rx + 5, static_cast<uint16_t>(fix));
}

void empty(const PenWire::Grid &grid) {
    int16_t value = -1;
    assert(!grid.available() && grid.anchorRow() == 255 && grid.anchorCol() == 255);
    assert(!grid.sample(0, 0, value) && value == 0);
}

void expect(const uint8_t *bytes, size_t length, Status status) {
    const auto parsed = PenWire::parse(bytes, length);
    assert(parsed.status == status);
    if (status == Status::Signal) {
        assert(parsed.tx1.available());
    } else {
        empty(parsed.tx1);
        empty(parsed.tx2);
    }
}

void boundariesAndCorruption() {
    // Fixed vector independent of compensate(). Payload sum 0x293bb,
    // compensation 0x6c45, checked sum 0x30000.
    Transfer rx = {0, 0, 0x5a, 0x5a, 0xa5, 0x45, 0x6c, 39, 0, 59, 0,
                   0, 0x80, 0xff, 0x7f, 0xff, 0xff};
    put(rx + 171, 0x1234);
    rx[173] = 1;
    rx[175] = 2;
    rx[177] = 1;
    put(rx + 337, 0x8123);
    expect(nullptr, sizeof rx, Status::BadInput);
    for (size_t n = 0; n < sizeof rx; ++n) {
        expect(rx, n, Status::BadInput);
        // Exactly n readable bytes before the ASan red zone, even for n=0.
        expect(rx + sizeof rx - n, n, Status::BadInput);
    }
    const size_t oversized[] = {340, 678, 5063, 5402, SIZE_MAX};
    for (size_t n : oversized) expect(rx, n, Status::BadInput);
#if SIZE_MAX > UINT32_MAX
    expect(rx, (size_t{1} << 32) + 339, Status::BadInput); // No truncation to 32 bits.
#endif

    const auto p = PenWire::parse(rx, sizeof rx);
    assert(p.status == Status::Signal);
    assert(p.tx1.anchorRow() == 39 && p.tx1.anchorCol() == 59);
    assert(p.tx2.anchorRow() == 1 && p.tx2.anchorCol() == 2);
    int16_t v = 0;
    assert(p.tx1.sample(0, 0, v) && v == -32768);
    assert(p.tx1.sample(0, 1, v) && v == 32767);
    assert(p.tx1.sample(0, 2, v) && v == -1);
    assert(p.tx1.sample(8, 8, v) && v == 0x1234);
    assert(p.tx2.sample(0, 0, v) && v == 1);
    assert(p.tx2.sample(8, 8, v) && v == -32477);
    assert(!p.tx2.sample(9, 0, v) && v == 0);
    assert(!p.tx1.sample(0, 9, v) && !p.tx1.sample(SIZE_MAX, SIZE_MAX, v));

    // Flip every bit independently, including both ends of the checksum.
    for (size_t i = 0; i < sizeof rx; ++i) {
        const auto status = i < 3 ? Status::Signal : i < 5 ? Status::BadMarker : Status::BadChecksum;
        for (unsigned bit = 1; bit < 256; bit *= 2) {
            rx[i] ^= static_cast<uint8_t>(bit);
            expect(rx, sizeof rx, status);
            rx[i] ^= static_cast<uint8_t>(bit);
        }
    }
}

void absence() {
    Transfer rx{};
    expect(rx, sizeof rx, Status::BadMarker);
    rx[3] = 0x5a;
    rx[4] = 0xa5;
    expect(rx, sizeof rx, Status::NoPen);
    rx[338] = 1;
    expect(rx, sizeof rx, Status::BadChecksum);
    put(rx + 7, 0x01ff);
    put(rx + 9, 0x80ff);
    rx[173] = 12;
    rx[175] = 15;
    compensate(rx);
    expect(rx, sizeof rx, Status::NoPen); // Ignore apparently live TX2.
    ++rx[177];
    expect(rx, sizeof rx, Status::BadChecksum); // Check before trusting sentinel.
    rx[9] = 8;
    put(rx + 173, 0xff);
    put(rx + 175, 0xff);
    compensate(rx);
    const auto single = PenWire::parse(rx, sizeof rx);
    assert(single.status == Status::Signal && single.tx1.anchorRow() == 0x01ff);
    assert(single.tx1.anchorCol() == 0x8008);
    empty(single.tx2);

    memset(rx, 0xec, sizeof rx);
    expect(rx, sizeof rx, Status::BusFiller);
    rx[3] = 0x5a;
    rx[4] = 0xa5;
    expect(rx, sizeof rx, Status::BusFiller);
    rx[338] = 0;
    expect(rx, sizeof rx, Status::BadChecksum);
    // Even a long 0xec prefix can be checksummed data. The wire layer
    // keeps the raw anchors for the consumer to range-check.
    put(rx + 337, 0x5ef8); // 166 * 0xecec + 0x5ef8 == 154 * 65536
    expect(rx, sizeof rx, Status::Signal);
}

void reusedBuffer() {
    Transfer rx{};
    auto current = PenWire::parse(rx, sizeof rx);
    assert(current.status == Status::BadMarker); // Cold read, no response.
    rx[3] = 0x5a;
    rx[4] = 0xa5;
    rx[7] = 39;
    rx[9] = 59;
    put(rx + 91, 1234); // TX1 center at (4,4).
    compensate(rx);
    // A repeated frame provides no proof of freshness. Keep both results
    // deterministic and let the caller qualify the transfer timestamp.
    for (unsigned i = 0; i < 2; ++i) {
        current = PenWire::parse(rx, sizeof rx);
        int16_t v;
        assert(current.status == Status::Signal && current.tx1.sample(4, 4, v) && v == 1234);
    }
    // A short read left a checksum-valid tail from the preceding transfer.
    current = PenWire::parse(rx, 338);
    assert(current.status == Status::BadInput);
    empty(current.tx1);
    empty(current.tx2);
    // Lift while the old cells and TX2 anchors remain in the same buffer.
    rx[7] = rx[9] = 0xff;
    compensate(rx);
    current = PenWire::parse(rx, sizeof rx);
    assert(current.status == Status::NoPen);
    empty(current.tx1);
    empty(current.tx2);
    rx[7] = rx[9] = 0;
    compensate(rx);
    current = PenWire::parse(rx, sizeof rx);
    assert(current.status == Status::Signal && !current.tx1.anchorRow() && !current.tx1.anchorCol());
}

void burst() {
    // Back-to-back odd lengths alternate alignment. Two failures, data,
    // silence and recovery. Never scan into a neighboring transfer.
    Transfer packets[6]{};
    for (auto &rx : packets) {
        rx[3] = 0x5a;
        rx[4] = 0xa5;
    }
    packets[0][3] = 0;
    packets[1][5] = 1;
    packets[2][7] = 1;
    put(packets[2] + 11, 0xffff); // Nonzero sum, zero compensation.
    packets[4][7] = packets[4][9] = 0xff;
    compensate(packets[4]);
    auto &last = packets[5];
    for (int i = 0; i < 81; ++i) {
        put(last + 11 + 2 * i, static_cast<uint16_t>(i + 1));
        put(last + 177 + 2 * i, static_cast<uint16_t>(-i - 1));
    }
    compensate(last);
    const Status expected[] = {Status::BadMarker, Status::BadChecksum, Status::Signal,
                               Status::NoPen, Status::NoPen, Status::Signal};
    expect(packets[0], sizeof packets, Status::BadInput);
    for (unsigned i = 0; i < 6; ++i) expect(packets[i], sizeof(Transfer), expected[i]);
    const auto p = PenWire::parse(last, sizeof last);
    for (int i = 0; i < 81; ++i) {
        const auto index = static_cast<size_t>(i);
        int16_t v = 0;
        assert(p.tx1.sample(index / 9, index % 9, v) && v == i + 1);
        assert(p.tx2.sample(index / 9, index % 9, v) && v == -i - 1);
    }
}
} // namespace

int main() {
    boundariesAndCorruption();
    absence();
    reusedBuffer();
    burst();
    puts("pframe: 2712 bit flips, lengths, absence, buffer reuse, burst and both 9x9 grids passed");
}
