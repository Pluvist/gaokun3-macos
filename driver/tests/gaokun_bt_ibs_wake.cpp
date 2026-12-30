// SPDX-License-Identifier: GPL-2.0-only
// Synthetic PIO, TTY and time. Use real GENI, IBS, resident pump and qbt.
#include <algorithm>
#include "rbt_bus.h"
#include "GaokunBtIbs.h"
#include "gk_runtime.h"
static unsigned steps;
static void countedStep(qbt *q) { ++steps; qbt_step(q); }
#define qbt_step countedStep
#include "GaokunBtPower.h"
#undef qbt_step

using namespace rbt;
static constexpr uint8_t wake = kIbsWakeInd, ack = kIbsWakeAck, sleepInd = kIbsSleepInd;
static const Bytes seed{3, 1, 0, 3, ack, wake, sleepInd};
static const Bytes event{4, 0xff, 3, sleepInd, wake, ack};
static void append(Bytes &dst, const Bytes &data) {
    dst.insert(dst.end(), data.begin(), data.end());
}
static Bytes firstFrame() {
    Bytes b{2, 1, 0, 60, 0};
    for (unsigned i = 0; i < 60; ++i) b.push_back(uint8_t(i + 201));
    return b; // three synchronous writes in the resident pump
}

struct Clock {
    uint64_t ms = 0;
    uint64_t nowMs() const { return ms; }
};

// The independent IBS API measures unsigned elapsed milliseconds. Put
// both the retry and idle interval across a full counter rollover.
static void packetRollover() {
    using Link = Wcn6855IbsLink<Uart, Clock>;
    using Tx = Link::Tx;
    for (bool idle : {false, true}) {
        Clock clock{UINT64_MAX - (idle ? 999u : 49u)};
        Bus bus;
        Uart uart{bus, 23};
        assert(!uart.initFifo());
        Link link(uart, clock);
        auto send = [&] { return link.transmit(seed.data(), seed.size()); };
        assert(send() == Tx::Waiting && link.delayMs() == 100);
        Bytes want{wake};
        if (!idle) {
            clock.ms = 49;
            assert(link.delayMs() == 1 && send() == Tx::Waiting && bus.tx == want);
            clock.ms = 50;
            assert(!link.delayMs() && send() == Tx::Waiting && link.delayMs() == 100);
            want.push_back(wake);
        }
        bus.rx = {wake, wake, ack, ack};
        size_t used = 0;
        assert(link.receivePacket(nullptr, 0, used) == Link::PacketRx::Progress && !used);
        assert(send() == Tx::Sent && link.ibs().wakeAcksRecv == 1);
        append(want, {ack, ack});
        append(want, seed);
        assert(bus.tx == want && link.delayMs() == 2000);
        if (idle) {
            clock.ms = 999;
            assert(link.delayMs() == 1 && link.transmit(nullptr, 0) == Tx::Idle && bus.tx == want);
            clock.ms = 1000;
            assert(!link.delayMs() && link.transmit(nullptr, 0) == Tx::Idle);
            want.push_back(sleepInd);
            assert(bus.tx == want && link.delayMs() == UINT32_MAX);
        }
        assert(bus.head == bus.rx.size() && !bus.us);
    }
    std::puts("PASS packet uint64 rollover: retry 99/100 ms, idle 1999/2000 ms, two wake indications");
}

// Exercise the separate packet API. The pending prefix is owned by the
// caller during wake, including at a retransmit or a terminal timeout.
static void packet(unsigned delta) {
    Clock clock;
    Bus bus;
    Uart uart{bus, 23};
    assert(!uart.initFifo());
    using Link = Wcn6855IbsLink<Uart, Clock>;
    using Tx = Link::Tx;
    using Rx = Link::PacketRx;
    Link link(uart, clock);
    const Bytes host = firstFrame();
    size_t used = 0, sent = 0;
    uint8_t out[16];
    auto send = [&] { return link.transmitQueued(host.data(), host.size(), host.size(), sent); };
    assert(link.transmit(seed.data(), seed.size()) == Tx::Waiting);
    bus.rx = {ack};
    assert(link.receivePacket(nullptr, 0, used) == Rx::Progress);
    assert(link.transmit(seed.data(), seed.size()) == Tx::Sent);
    clock.ms = 2000;
    assert(link.transmit(nullptr, 0) == Tx::Idle && link.delayMs() == UINT32_MAX);
    Bytes want{wake};
    append(want, seed);
    want.push_back(sleepInd);
    assert(bus.tx == want);

    // An old ACK after the first event belongs to the preceding sleep.
    append(bus.rx, event);
    append(bus.rx, {ack, wake});
    assert(link.receivePacket(out, 3, used) == Rx::NeedSpace && used == 3);
    assert(send() == Tx::Waiting && !sent && bus.tx == want);
    assert(link.receivePacket(out, sizeof(out), used) == Rx::Event);
    assert(Bytes(out, out + used) == event);
    used = 0;
    want.push_back(ack);
    const auto start = clock.ms;
    for (unsigned i = 0; i * 100 < delta && i < 10; ++i) {
        assert(send() == Tx::Waiting && !sent && link.delayMs() == 100);
        want.push_back(wake);
        assert(bus.tx == want);
        clock.ms = start + std::min(delta, 100 * (i + 1));
    }
    if (delta > 1000) {
        assert(send() == Tx::Failed && !sent);
        ++clock.ms;
        bus.rx.push_back(ack);
        assert(link.receivePacket(out, sizeof(out), used) == Rx::Failed);
        assert(send() == Tx::Failed && !sent && link.delayMs() == UINT32_MAX && bus.tx == want);
        return;
    }
    append(bus.rx, {wake, ack, ack});
    append(bus.rx, event);
    assert(link.receivePacket(nullptr, 0, used) == Rx::Progress && !used);
    assert(link.receivePacket(out, sizeof(out), used) == Rx::Event && Bytes(out, out + used) == event);
    assert(send() == Tx::Sent && sent == host.size());
    want.push_back(ack);
    append(want, host);
    assert(bus.tx == want && link.ibs().wakeAcksRecv == 2 && link.delayMs() == 2000);
    clock.ms += 2000;
    want.push_back(sleepInd);
    assert(link.transmit(nullptr, 0) == Tx::Idle && link.delayMs() == UINT32_MAX);
    assert(!bus.us && bus.tx == want && bus.head == bus.rx.size());
}

struct Resident {
    static inline Resident *s;
    static constexpr unsigned start = 2050;
    Bus bus;
    Uart port{bus, 23};
    PowerRequest power;
    Bytes tx = seed, got, want = seed;
    unsigned ms = 0, pauses = 0, taken = 0, delta = 0, clocks = 0;
    unsigned beforeSteps = 0, beforePolls = 0, beforeClocks = 0, quietSteps = 0;
    bool active = false, stopping = false;
    TtyLink tty{
        [](bool on){ s->active = on; },
        []{ return s->active; }, []{ return unsigned(s->active || s->stopping); },
        []{
            // In one case the TTY check spans the retry tick. This pass
            // must still retry before the ACK on the next pass.
            if (s->delta == 101 && s->ms == start + 99) ++s->ms;
            return unsigned(s->tx.size() - s->taken);
        },
        [](unsigned gen, uint8_t *p, unsigned n){
            assert(gen == 1 && s->active);
            n = std::min(n, unsigned(s->tx.size() - s->taken));
            std::copy_n(s->tx.data() + s->taken, n, p);
            s->taken += n;
            return n;
        },
        [](unsigned gen, const uint8_t *p, unsigned n){
            assert(gen == 1 && s->active);
            // No further input arrives to prompt a flush before the ACK.
            if (s->ms < start + 5) return 0u;
            n = std::min(n, 2u);
            s->got.insert(s->got.end(), p, p + n);
            return n;
        },
        [](unsigned gen){ return gen == 1 && s->stopping && s->taken == s->tx.size(); },
        [](bool *a, unsigned *d, bool *stop){
            *a = s->active; *d = unsigned(s->stopping); *stop = s->stopping;
            return unsigned(s->active || s->stopping);
        }
    };
    void tick() {
        assert(ms <= start + delta + 4000);
        if (ms < start) return;
        const unsigned t = ms - start;
        if (!t) {
            want.push_back(sleepInd);
            assert(bus.tx == want);
            append(tx, firstFrame());
            append(bus.rx, {wake, ack}); // simultaneous wake and stale ACK
        }
        if (t == 1) append(bus.rx, event);
        if (t == 6) {
            assert(got == event && bus.head == bus.rx.size());
            beforeSteps = steps; beforePolls = bus.polls; beforeClocks = clocks;
        }
        if (t == 99) {
            quietSteps = steps - beforeSteps;
            assert(bus.polls - beforePolls == 93 && clocks - beforeClocks <= 93 * 8);
        }
        if (t <= delta) {
            assert(bus.tx == want);
            if (!t) want.push_back(ack);
            if (t == 99 && delta == 101) want.push_back(wake);
            if (t == 121) {
                // The peer wakes alone while the local ACK is outstanding.
                bus.rx.push_back(wake);
                want.push_back(ack);
            }
            if (t == delta) {
                append(bus.rx, {wake, ack, ack});
                append(bus.rx, seed);
                want.push_back(ack);
                append(want, firstFrame());
            } else if (t % 100 == 0 && t < 1000) want.push_back(wake);
        }
        if (t == delta + 1) {
            assert(bus.tx.size() == want.size() - 33);
            assert(std::equal(bus.tx.begin(), bus.tx.end(), want.begin()));
        }
        if (t == delta + 2) assert(bus.tx == want);
        if (t == delta + 2003) {
            want.push_back(sleepInd);
            assert(bus.tx == want);
            beforeSteps = steps; beforePolls = bus.polls;
        }
        if (t == delta + 4000) {
            assert(steps == beforeSteps && bus.polls - beforePolls == 1997);
            active = false; stopping = true;
        }
    }
    unsigned run(unsigned after) {
        s = this;
        delta = after;
        steps = 0;
        assert(!port.initFifo());
        power.tty = &tty;
        power.streamClock = []() -> uint64_t { assert(++s->clocks < 100000); return s->ms; };
        assert(power.claim() && power.arm() && power.begin(false));
        const auto result = holdPower(power, port, LocalInfo{}, [](unsigned n){
            assert(n == 1);
            ++s->pauses; s->ms += n; s->tick();
        });
        const bool timeout = delta > 1000;
        assert(!strcmp(result, timeout ? "core-tx" : "power-ok"));
        assert(ms == start + (timeout ? 1000 : delta + 4000) && !bus.us);
        assert(pauses + unsigned(delta == 101) == ms);
        Bytes wanted = event;
        if (!timeout) {
            append(wanted, seed);
            assert(power.metrics.wake == 1 && power.metrics.sleep == 2);
            assert(power.metrics.ack == 2 + unsigned(delta > 121));
        }
        assert(got == wanted && bus.tx == want && taken == tx.size() && bus.head == bus.rx.size());
        std::printf("ack_delta=%u result=%s tx=%zu rx=%zu pauses=%u steps=%u clocks=%u wait_steps_93ms=%u\n",
                    delta, result, bus.tx.size(), got.size(), pauses, steps, clocks, quietSteps);
        return quietSteps;
    }
};

int main() {
    packetRollover();
    unsigned redundant = 0;
    for (unsigned delta : {99u, 100u, 101u, 999u, 1000u, 1001u}) {
        packet(delta);
        redundant += Resident{}.run(delta);
    }
    std::puts("PASS packet + resident: simultaneous wake, blocked RX, exact first frame, duplicate ACK, timeout");
    if (redundant) {
        std::printf("FAIL %u qbt_step calls without input or a due timer during wake\n", redundant);
        return 1;
    }
    std::puts("PASS no silent wake steps, same 1 ms polling and pauses, no idle writes");
}
