// SPDX-License-Identifier: BSD-2-Clause-Patent
// clang++ -std=c++17 -O2 tests/ppeak_host.cpp -o ppeak_host
// Synthetic HPP3 frames only. Floating point is confined to the host oracle.
#include "../board/gaokun3/native/GaokunPenPeak.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <initializer_list>

namespace {
using gkpen::PenWire;
using gkpen::TipCandidate;
using Status = TipCandidate::Status;

// Exercise the real decoder. Keep the byte buffer alive for the entire solve.
struct Fixture {
    uint8_t bytes[PenWire::frameBytes] = {0, 0, 0, 0x5a, 0xa5};

    void word(int index, int value) {
        bytes[7 + 2*index] = uint8_t(value);
        bytes[8 + 2*index] = uint8_t(uint16_t(value) >> 8);
    }

    Fixture(int row = 15, int col = 32) {
        word(0, row);
        word(1, col);
        word(83, 0xff);
        word(84, 0xff);
    }

    void put(int r, int c, int value) { word(2 + r*9 + c, value); }

    PenWire decode() {
        unsigned sum = 0;
        for (unsigned i = 7; i < sizeof(bytes); i += 2)
            sum += unsigned(bytes[i]) + (unsigned(bytes[i+1]) << 8);
        bytes[5] = uint8_t(0u - sum);
        bytes[6] = uint8_t((0u - sum) >> 8);
        return PenWire::parse(bytes, sizeof(bytes));
    }

    TipCandidate solve() { return estimateTip(decode()); }
};

void reject(TipCandidate tip, Status why) {
    assert(!tip.valid() && tip.status == why && !tip.rowQ10 && !tip.colQ10);
}

void rejection() {
    reject(gkpen::estimateTip({}), Status::NoSignal);
    Fixture f;
    f.put(4, 4, 3000);
    auto valid = f.decode();
    assert(gkpen::estimateTip(valid).valid());
    valid.status = PenWire::Status::BadChecksum;
    reject(gkpen::estimateTip(valid), Status::NoSignal);
    f.bytes[5] ^= 1;
    reject(gkpen::estimateTip(PenWire::parse(f.bytes, sizeof(f.bytes))), Status::NoSignal);
    Fixture tx2(255, 255);
    tx2.word(83, 15);
    tx2.word(84, 32);
    tx2.word(85+40, 3000);
    reject(tx2.solve(), Status::NoSignal);
    for (int bad : {40, 255, 256, 65535}) {
        Fixture r(bad, 0), c(0, bad == 40 ? 60 : bad);
        r.put(4, 4, 3000);
        c.put(4, 4, 3000);
        reject(r.solve(), Status::InvalidAnchor);
        reject(c.solve(), Status::InvalidAnchor);
    }
    f.put(4, 4, 199);
    f.put(4, 5, 3000);
    reject(f.solve(), Status::Weak);
    f.put(4, 4, 200);
    f.put(4, 5, -32768);
    assert(f.solve().valid());
    f.put(6, 5, 199); // one count below seed is still a competing lobe
    reject(f.solve(), Status::Ambiguous);
    f.put(6, 5, 200);
    reject(f.solve(), Status::Ambiguous);
    f.put(6, 5, 32767);
    reject(f.solve(), Status::Ambiguous);
    f.put(6, 5, 0);
    f.put(5, 5, 200);
    reject(f.solve(), Status::Ambiguous); // diagonal tie
    f.put(4, 5, 200);
    reject(f.solve(), Status::Ambiguous); // L-shaped tie
    f.put(5, 4, 200);
    const auto split = f.solve();
    assert(split.valid() && split.rowQ10 == 16*1024 && split.colQ10 == 33*1024);
    f.put(4, 6, 200);
    reject(f.solve(), Status::Ambiguous);

    Fixture broad;
    for (int r = 3; r <= 5; ++r)
        for (int c = 3; c <= 5; ++c)
            broad.put(r, c, 2000 - (r-4)*(r-4)*200 - (c-4)*(c-4)*200);
    assert(broad.solve().valid());
    broad.put(4, 6, 1001);
    reject(broad.solve(), Status::Ambiguous);
    Fixture clipped;
    for (int i = 0; i <= 4; ++i) clipped.put(4, 4+i, 1000+i*500);
    reject(clipped.solve(), Status::Truncated);
}

void frameSequence() {
    Fixture live(3, 58);
    live.put(4, 4, 3500);
    live.put(4, 5, 1500);
    // An uninitialized frame and even a forged Signal without TX1 are inert.
    PenWire cold{};
    reject(gkpen::estimateTip(cold), Status::NoSignal);
    cold.status = PenWire::Status::Signal;
    reject(gkpen::estimateTip(cold), Status::NoSignal);
    const auto first = live.solve();
    assert(first.valid());
    // A stationary pen and a stale copy are indistinguishable to geometry.
    // Timing and proximity stay with the caller. No ambiguous frame may
    // inherit the last candidate.
    const auto repeat = live.solve();
    assert(repeat.valid() && repeat.colQ10 == first.colQ10 && repeat.rowQ10 == first.rowQ10);
    for (size_t n = 0; n < sizeof(live.bytes); ++n)
        reject(gkpen::estimateTip(PenWire::parse(live.bytes, n)), Status::NoSignal);
    Fixture lift;
    for (size_t i = 5; i < sizeof(lift.bytes); ++i) lift.bytes[i] = 0;
    reject(lift.solve(), Status::NoSignal);
    live.word(0, 255);
    live.word(1, 255);
    reject(live.solve(), Status::NoSignal); // stale samples under absent anchors
    Fixture next(35, 1);
    next.put(4, 4, 5000);
    const auto fresh = next.solve();
    assert(fresh.valid() && fresh.rowQ10 == 35*1024+512 && fresh.colQ10 == 1536);
}

void weakClutter() {
    // A strip of sub-seed noise across an empty gap can carry more total
    // energy than the peak, without a single qualifying secondary maximum.
    for (int direction : {-1, 1}) {
        for (bool transpose : {false, true}) {
            Fixture f;
            f.put(4, 4, 400);
            const int edge = 4 + direction*2;
            for (int j = 2; j <= 6; ++j)
                f.put(transpose ? j : edge, transpose ? edge : j, 199);
            const auto p = f.solve();
            assert(p.valid() && p.rowQ10 == 15*1024+512 && p.colQ10 == 32*1024+512);
        }
    }
}

void geometry() {
    for (int row = 0; row < 40; ++row) {
        for (int col = 0; col < 60; ++col) {
            Fixture f(row, col);
            for (int r = 0; r < 9; ++r) {
                for (int c = 0; c < 9; ++c) {
                    const int y = row+r-4, x = col+c-4;
                    const bool real = y >= 0 && y < 40 && x >= 0 && x < 60;
                    f.put(r, c, real ? -32768 : 32767);
                }
            }
            f.put(4, 4, 32767);
            const auto p = f.solve();
            assert(p.valid() && p.rowQ10 == row*1024+512 && p.colQ10 == col*1024+512);
        }
    }
    // A partial window at each corner, with large off-panel crosstalk.
    // Weights 5:2:1 shift the estimate by 1/4 row and 1/8 column inward.
    for (int dr : {-1, 1}) {
        for (int dc : {-1, 1}) {
            const int row = dr > 0 ? 0 : 39, col = dc > 0 ? 0 : 59;
            Fixture f(row, col);
            f.put(4-dr, 4, 32767);
            f.put(4, 4-dc, 32767);
            f.put(4, 4, 20000);
            f.put(4+dr, 4, 8000);
            f.put(4, 4+dc, 4000);
            const auto p = f.solve();
            assert(p.valid() && p.rowQ10 == row*1024+512+dr*256);
            assert(p.colQ10 == col*1024+512+dc*128);
        }
    }
    // Known bilinear weights, exact across ties and all sub-cell phases.
    for (int y = 0; y <= 32; ++y) {
        for (int x = 0; x <= 32; ++x) {
            Fixture f(10 + (y > 16), 45 + (x > 16));
            const int r = 4 - (y > 16), c = 4 - (x > 16);
            f.put(r, c, 16*(32-y)*(32-x));
            f.put(r+1, c, 16*y*(32-x));
            f.put(r, c+1, 16*(32-y)*x);
            f.put(r+1, c+1, 16*y*x);
            const auto p = f.solve();
            assert(p.valid() && p.rowQ10 == 10*1024+512+32*y && p.colQ10 == 45*1024+512+32*x);
        }
    }
}

void accuracy() {
    int worst = 0, count = 0;
    for (double sigma : {0.55, 0.7, 0.9}) {
        for (int gain : {2000, 9000}) {
            for (int dy = -24; dy <= 24; ++dy) {
                int previous = -1;
                for (int dx = -24; dx <= 24; ++dx) {
                    Fixture f;
                    for (int r = 0; r < 9; ++r) {
                        for (int c = 0; c < 9; ++c) {
                            const double y = r-4-dy/32.0, x = c-4-dx/32.0;
                            const double v = gain * std::exp(-(x*x+y*y)/(2*sigma*sigma));
                            f.put(r, c, int(v+0.5) + (r == 4 ? 150 : 0));
                        }
                    }
                    const auto p = f.solve();
                    assert(p.valid() && p.colQ10 > previous);
                    previous = p.colQ10;
                    const int er = std::abs(p.rowQ10 - (15*1024+512+32*dy));
                    const int ec = std::abs(p.colQ10 - (32*1024+512+32*dx));
                    if (er > worst) worst = er;
                    if (ec > worst) worst = ec;
                    ++count;
                }
            }
        }
    }
    std::printf("TX1 synthetic Gaussian sweep: %d frames, worst axis error %d/1024 cell\n", count, worst);
    assert(worst <= 32);
}
} // namespace

int main() {
    rejection();
    frameSequence();
    weakClutter();
    geometry();
    accuracy();
}
