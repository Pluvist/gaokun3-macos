// SPDX-License-Identifier: BSD-2-Clause-Patent
// clang++ -std=c++17 tests/pspitx_host.cpp -o pspitx_host
#include "../board/gaokun3/native/Himax/GaokunPenTransport.h"
#include "../board/gaokun3/native/GaokunPenWire.h"
#undef NDEBUG
#include <assert.h>
#include <stdio.h>

namespace {
using namespace gkpen::spi20;
static_assert(wireBytes == 339);
static_assert(wireBytes == gkpen::PenWire::frameBytes);

// Synthetic transport only. No register access, writes, reset or master API.
struct Mock {
    Peer live{7, 0x83121a00U, 12000000, 20, 0, 0, true, true};
    Edge pending{7, 1000, 1600};
    bool latched = true;
    uint64_t now = 1010;
    unsigned calls = 0;
    Completion replies[2] = {{Completion::Done, 339}, {Completion::Done, 339}};
    unsigned elapsed[2] = {226, 226};
    enum Change { None, Lost, Rebound, Stopped, Reclocked } change = None;
    const uint8_t *payload = nullptr;
    uint8_t before = 0xaa, rx[wireBytes]{}, after = 0xbb;

    Edge takeEdge() {
        if (!latched) return {};
        latched = false;
        return pending;
    }
    Peer peer() const { return live; }
    uint64_t nowUs() const { return now; }
    Completion transfer(uint64_t generation, const uint8_t *tx, uint8_t *out,
                        unsigned length, uint64_t deadlineUs) {
        assert(calls < 2 && generation == live.generation && !latched);
        assert(deadlineUs == pending.deadlineUs && now < deadlineUs);
        assert(out == rx && length == 339 && tx[0] == 0xf5 && tx[1] == 0x30);
        for (unsigned i = 2; i < length; ++i) assert(tx[i] == 0);
        const Completion result = replies[calls];
        // Arbitrary RX prefix and body. Even a full buffer can accompany
        // an I/O fault, and a short transfer leaves stale bytes in the tail.
        for (unsigned i = 0; i < result.bytes && i < length; ++i)
            out[i] = payload ? payload[i] : uint8_t(13 * i + 9);
        now += elapsed[calls++];
        if (change == Lost) live.acquired = false;
        if (change == Rebound) ++live.generation;
        if (change == Stopped) live.cascadeReady = false;
        if (change == Reclocked) live.clockHz = 6000000;
        return result;
    }

    void check(Read::Status expected, unsigned attempts) {
        const Read frame = readFrame(*this, rx);
        assert(frame.status == expected && calls == attempts);
        assert(before == 0xaa && after == 0xbb);
        if (expected == Read::Complete) {
            assert(frame.wire == rx && frame.irqUs == pending.irqUs);
            assert(frame.generation == pending.generation);
            for (unsigned i = 0; i < 339; ++i)
                assert(frame.wire[i] == uint8_t(13 * i + 9));
        } else {
            assert(!frame.wire && !frame.irqUs && !frame.generation);
        }
        // No polling, retry on the next call, or speculative header read.
        assert(readFrame(*this, rx).status == Read::NoEdge && calls == attempts);
    }
};

void guards() {
    Mock idle;
    idle.latched = false;
    idle.check(Read::NoEdge, 0);
    const auto reject = [](Peer peer) {
        Mock m;
        m.live = peer;
        m.check(Read::PeerUnavailable, 0);
    };
    reject({});
    const Peer good = Mock{}.live;
    Peer p = good;
    p.bus = 6; reject(p); // same IC ID on THPA
    p = good; p.cs = 1; reject(p);
    p = good; p.mode = 3; reject(p);
    p = good; p.clockHz = 0; reject(p);
    p = good; p.clockHz = 12000001; reject(p);
    p = good; p.acquired = false; reject(p);
    p = good; p.cascadeReady = false; reject(p);
    p = good; ++p.generation; reject(p);
    for (unsigned bit = 0; bit < 32; ++bit) {
        p = good;
        p.chipId ^= uint32_t(1) << bit;
        reject(p);
    }
}

void timing() {
    Mock exact;
    exact.pending.deadlineUs = exact.now + 226;
    exact.check(Read::Complete, 1);
    for (unsigned budget = 0; budget < 226; ++budget) {
        Mock m;
        m.pending.deadlineUs = m.now + budget;
        m.check(Read::Expired, 0);
    }
    Mock slow;
    slow.live.clockHz = 11999999; // ceil to 227 us
    slow.pending.deadlineUs = slow.now + 226;
    slow.check(Read::Expired, 0);
    Mock stale;
    stale.now = stale.pending.deadlineUs + 1;
    stale.check(Read::Expired, 0);
    Mock future;
    future.pending.irqUs = future.now + 1;
    future.check(Read::Expired, 0);
    Mock late;
    late.pending.deadlineUs = late.now + 226;
    late.elapsed[0] = 227;
    late.check(Read::Expired, 1);
    Mock early;
    early.elapsed[0] = 224;
    early.check(Read::IoError, 1);
    Mock rounded;
    rounded.elapsed[0] = 225;
    rounded.check(Read::Complete, 1);
    Mock slower;
    slower.live.clockHz = 6000000;
    slower.check(Read::IoError, 1); // 226 us would require twice the declared rate
    Mock wrap;
    wrap.now = UINT64_MAX - 226;
    wrap.pending.deadlineUs = UINT64_MAX;
    wrap.elapsed[0] = 227;
    wrap.check(Read::Expired, 1);
}

void faults() {
    const Completion busy{Completion::BusyBeforeStart, 0};
    Mock retry;
    retry.replies[0] = busy;
    retry.elapsed[0] = 4;
    retry.pending.deadlineUs = retry.now + 4 + 226;
    retry.check(Read::Complete, 2);
    Mock wedged;
    wedged.replies[0] = wedged.replies[1] = busy;
    wedged.elapsed[0] = wedged.elapsed[1] = 0;
    wedged.check(Read::Busy, 2);
    Mock delayed;
    delayed.replies[0] = busy;
    delayed.elapsed[0] = 5;
    delayed.pending.deadlineUs = delayed.now + 4 + 226;
    delayed.check(Read::Expired, 1);
    for (unsigned n = 0; n <= 340; ++n) {
        Mock m;
        m.replies[0] = {Completion::Done, n};
        m.check(n == 339 ? Read::Complete : Read::BadLength, 1);
        Mock error;
        error.replies[0] = {Completion::Fault, n};
        error.check(Read::IoError, 1);
    }
    Mock partial;
    partial.replies[0] = {Completion::BusyBeforeStart, 1};
    partial.check(Read::IoError, 1);
#if SIZE_MAX > UINT32_MAX
    Mock wide;
    wide.replies[0].bytes = (size_t{1} << 32) + 339;
    wide.check(Read::BadLength, 1);
#endif
    const Mock::Change changes[] = {Mock::Lost, Mock::Rebound, Mock::Stopped, Mock::Reclocked};
    for (auto change : changes) {
        Mock lost;
        lost.change = change;
        lost.check(Read::PeerUnavailable, 1);
        Mock cancelled;
        cancelled.change = change;
        cancelled.replies[0] = busy;
        cancelled.check(Read::PeerUnavailable, 1);
    }
}

void stream() {
    using gkpen::PenWire;
    Mock m;
    m.live.acquired = false;
    m.check(Read::PeerUnavailable, 0); // cold
    m.live.acquired = true;
    ++m.live.generation;
    m.latched = true;
    m.check(Read::PeerUnavailable, 0); // pending event from before acquisition

    const uint8_t lift[wireBytes] = {0x91, 0x80, 0x12, 0x5a, 0xa5};
    uint8_t signal[wireBytes] = {0x91, 0x80, 0x12, 0x5a, 0xa5, 0xe2, 0xfb, 10, 0, 20};
    signal[92] = 4; // synthetic TX1 center 1024
    uint64_t irq = 5000;
    for (unsigned i = 0; i < 240; ++i) {
        // EGoTouchRev linux_port_status.md 3.3, measured alternating gaps.
        // Here the next edge is a synthetic deadline, never a driver default.
        const unsigned gap = i % 2 ? 5290 : 3040;
        const bool present = i % 4 == 1 || i % 4 == 2;
        m.payload = present ? signal : lift;
        m.pending = {m.live.generation, irq, irq + gap};
        m.now = irq + 43;
        m.latched = true;
        m.calls = 0;
        m.elapsed[0] = 252;
        m.replies[0].bytes = i == 2 ? 338 : wireBytes;
        if (i == 6) ++signal[7];
        if (i == 10) {
            m.payload = m.rx; // cached previous bytes, no time on the wire
            m.elapsed[0] = 0;
        }
        const Read frame = readFrame(m, m.rx);
        assert(m.calls == 1 && !m.latched);
        if (i == 2 || i == 10) {
            // Both stale buffers would still pass the real parser.
            assert(PenWire::parse(m.rx, wireBytes).status == PenWire::Status::Signal);
            assert(frame.status == (i == 2 ? Read::BadLength : Read::IoError));
            assert(!frame.wire && !frame.irqUs && !frame.generation);
        } else {
            assert(frame.status == Read::Complete && frame.irqUs == irq);
            assert(frame.generation == m.live.generation);
            const auto parsed = PenWire::parse(frame.wire, wireBytes);
            if (i == 6) {
                assert(parsed.status == PenWire::Status::BadChecksum);
                --signal[7];
            } else {
                assert(parsed.status == (present ? PenWire::Status::Signal : PenWire::Status::NoPen));
            }
            if (i == 119) {
                ++m.live.generation; // disconnect/rebind before delayed delivery
                assert(frame.generation != m.peer().generation);
                m.latched = true;
                m.check(Read::PeerUnavailable, 1);
            }
        }
        irq += gap;
    }
}
}

int main() {
    guards();
    timing();
    faults();
    stream();
    puts("PSPITX guards, timing, retries, peer loss and 240 synthetic PenWire events passed");
}
