// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "rbt_bus.h"
#include "GaokunBtIbs.h"

using namespace rbt;
struct Clock {
    uint64_t now = 0;
    uint64_t nowMs() const { return now; }
};
using Link = Wcn6855IbsLink<Uart, Clock>;
using Tx = Link::Tx;
using Rx = Link::Rx;
struct Rig {
    Bus b;
    Clock clock;
    Uart uart{b, 23};
    Link link{uart, clock};
    Rig() { assert(!uart.initFifo()); }
    void feed(const Bytes &v) { b.rx.insert(b.rx.end(), v.begin(), v.end()); }
    void control(uint8_t x) {
        feed({x});
        size_t n;
        assert(link.receive(nullptr, 0, n) == Rx::Progress && !n);
    }
};

static const uint8_t packet[] = {1, 3, 12, 0};
static void crossing() {
    Rig r;
    auto &link = r.link;
    auto &b = r.b;
    assert(link.delayMs() == UINT32_MAX);
    assert(link.transmit(nullptr, 0) == Tx::Idle && !b.starts);
    assert(link.transmit(packet, 3) == Tx::Invalid && !b.starts);
    assert(link.transmit(packet, 0) == Tx::Invalid && !b.starts);
    const uint8_t event[] = {4, 14, 0};
    assert(link.transmit(event, 3) == Tx::Invalid && !b.starts);
    assert(link.transmit(packet, 4) == Tx::Waiting && link.delayMs() == 100);
    r.clock.now = 99;
    r.control(0xfd);
    assert(link.transmit(packet, 4) == Tx::Waiting && link.delayMs() == 1);
    assert(link.ibs().txState == IbsState::Waking && link.ibs().rxState == IbsState::Awake);
    r.clock.now = 100;
    assert(link.transmit(packet, 4) == Tx::Waiting && link.delayMs() == 100);
    assert(b.tx == Bytes({0xfd, 0xfc, 0xfd}));
    // ACL header and payload contain fake ACKs. Real ACK is at the boundary.
    r.feed({2, 0xfc, 0xfe, 3, 0, 0xfd, 0xfc, 0xfe, 0xfc});
    uint8_t bytes[8]{};
    size_t n;
    assert(link.receive(bytes, 7, n) == Rx::NeedSpace && n == 7);
    assert(link.transmit(packet, 4) == Tx::Waiting && b.tx.size() == 3);
    assert(link.receive(bytes + 7, 1, n) == Rx::Progress && n == 1);
    assert(link.ibs().wakeAcksRecv == 1 && link.ibs().wakeIndsSent == 2);
    assert(link.transmit(packet, 4) == Tx::Sent && link.delayMs() == 2000);
    assert(b.tx == Bytes({0xfd, 0xfc, 0xfd, 1, 3, 12, 0}));
    r.clock.now = 2099;
    r.control(0xfc); // duplicate ACK cannot extend the idle timer
    r.control(0xfd); // peer wake also cannot extend the TX idle timer
    assert(link.transmit(nullptr, 0) == Tx::Idle && link.delayMs() == 1);
    r.clock.now++;
    assert(link.transmit(packet, 4) == Tx::Sent && link.delayMs() == 2000);
    r.clock.now += 2000;
    assert(link.transmit(nullptr, 0) == Tx::Idle && link.delayMs() == UINT32_MAX);
    assert(link.ibs().txState == IbsState::Asleep && link.ibs().rxState == IbsState::Awake);
    r.control(0xfe);
    assert(link.ibs().rxState == IbsState::Asleep);
    r.control(0xfd);
    assert(link.ibs().txState == IbsState::Asleep && link.delayMs() == UINT32_MAX);
    assert(b.tx == Bytes({0xfd, 0xfc, 0xfd, 1, 3, 12, 0, 0xfc, 1, 3, 12, 0, 0xfe, 0xfc}));
    assert(!b.us);
}

static void fragmented() {
    // Event, ACL, SCO, ISO with upper flags set, then four empty bodies.
    const Bytes frames{4, 0xfd, 3, 0xfe, 0xfd, 0xfc, 2, 0xfc, 0xfe, 3, 0, 0xfd, 0xfe, 0xfc,
                       3, 0xfe, 0xfc, 2, 0xfd, 0xfc, 5, 0xfc, 0xfe, 1, 0xc0, 0xfc,
                       4, 14, 0, 2, 1, 0, 0, 0, 3, 1, 0, 0, 5, 1, 0, 0, 0};
    Bytes wire{0xfd};
    wire.insert(wire.end(), frames.begin(), frames.end());
    wire.insert(wire.end(), {0xfe, 0xfd, 0xfd, 0xfe});
    unsigned cases = 0;
    for (size_t split = 0; split <= wire.size(); ++split) {
        for (size_t room = 1; room <= wire.size(); ++room) {
            Rig r;
            Bytes out;
            for (size_t end : {split, wire.size()}) {
                r.b.rx.assign(wire.begin(), wire.begin() + end);
                for (;;) {
                    size_t n = 99;
                    const auto state = r.link.receive(nullptr, 0, n);
                    assert(!n);
                    if (state == Rx::Idle) break;
                    if (state == Rx::Progress) continue;
                    assert(state == Rx::NeedSpace);
                    const auto polls = r.b.polls, pops = r.b.fifoReads, writes = r.b.starts;
                    assert(r.link.receive(nullptr, 0, n) == Rx::NeedSpace && !n);
                    assert(polls == r.b.polls && pops == r.b.fifoReads && writes == r.b.starts);
                    uint8_t tmp[64];
                    const auto status = r.link.receive(tmp, room, n);
                    assert((status == Rx::NeedSpace || status == Rx::Progress) && n && n <= room);
                    out.insert(out.end(), tmp, tmp + n);
                }
            }
            assert(out == frames && r.b.tx == Bytes({0xfc, 0xfc, 0xfc}) && !r.b.us);
            assert(r.link.ibs().sleepIndsRecv == 2 && !r.link.ibs().wakeAcksRecv);
            ++cases;
        }
    }
    std::printf("fragmentation and pressure: %u split/room cases passed\n", cases);
}

static void stalledConsumer() {
    Rig r;
    r.feed({4, 14, 0, 0xfc});
    size_t n;
    uint8_t out[13];
    assert(r.link.receive(nullptr, 0, n) == Rx::NeedSpace && !n);
    assert(r.link.transmit(packet, 4) == Tx::Waiting && !r.b.starts);
    assert(r.link.delayMs() == UINT32_MAX);
    assert(r.link.receive(out, 3, n) == Rx::Progress && n == 3);
    assert(!r.link.ibs().wakeAcksRecv);
    assert(r.link.transmit(packet, 4) == Tx::Waiting && r.b.tx == Bytes({0xfd}));
    r.control(0xfc);
    assert(r.link.transmit(packet, 4) == Tx::Sent);
    r.feed({4, 14, 0, 0xff}); // malformed next indicator poisons the batch
    assert(r.link.receive(out, sizeof(out), n) == Rx::Failed && !n);

    for (uint8_t type : {2, 5}) {
        Rig f;
        Bytes frame{type, 0xfe, 0xfc, 0xff, 0xff};
        frame.resize(5 + (type == 2 ? 65535 : 16383), 0xfd);
        f.feed(frame);
        f.feed({0xfd});
        Bytes received;
        for (;;) {
            const auto state = f.link.receive(out, sizeof(out), n);
            if (state == Rx::Idle) break;
            assert((state == Rx::Progress || state == Rx::NeedSpace) && n);
            received.insert(received.end(), out, out + n);
        }
        assert(received == frame && f.b.tx == Bytes({0xfc}) && !f.b.us);
    }
}

static void faults() {
    Rig r;
    for (unsigned i = 0; i < 10; ++i) {
        assert(r.link.transmit(packet, 4) == Tx::Waiting);
        r.clock.now += 100;
    }
    assert(r.link.transmit(packet, 4) == Tx::Failed && r.link.delayMs() == UINT32_MAX);
    assert(r.b.tx == Bytes(10, 0xfd));
    for (unsigned fault = 0; fault < 6; ++fault) {
        Rig f;
        uint8_t out[64];
        size_t n;
        if (fault == 0) {
            f.b.stall = true;
            assert(f.link.transmit(packet, 4) == Tx::Failed);
        } else if (fault <= 3) {
            f.b.stall = fault == 1;
            f.b.faultOnPop = fault == 2;
            f.feed({uint8_t(fault == 3 ? 1 : 0xfd)});
            assert(f.link.receive(out, sizeof(out), n) == Rx::Failed);
        } else {
            assert(f.link.transmit(packet, 4) == Tx::Waiting);
            f.control(0xfc);
            f.b.stall = true;
            f.clock.now += 2000;
            assert((fault == 4 ? f.link.transmit(packet, 4) : f.link.transmit(nullptr, 0)) == Tx::Failed);
        }
        const auto starts = f.b.starts, polls = f.b.polls;
        f.b.stall = false;
        f.feed({0xfc});
        assert(f.link.receive(out, 64, n) == Rx::Failed && !n);
        assert(f.link.transmit(packet, 4) == Tx::Failed && f.link.delayMs() == UINT32_MAX);
        assert(f.b.starts == starts && f.b.polls == polls);
    }
}

// At the last retry deadline the owner must service available RX first.
// A queued frame stays owned by the caller until a confirmed TX completion.
static void queuedWakeDeadline() {
    using P = Link::PacketRx;
    const Bytes queue{1, 3, 12, 0, 2, 1, 0, 3, 0, 0xfc, 0xfd, 0xfe};
    const Bytes event{4, 14, 4, 1, 3, 12, 0};
    const Bytes acl(queue.begin() + 4, queue.end());
    for (unsigned mode = 0; mode < 3; ++mode) {
        Rig r;
        auto &link = r.link;
        auto &b = r.b;
        r.clock.now = UINT32_MAX - 177ull; // first retry interval crosses 2^32 ms
        size_t consumed = 99, used = 0;
        uint8_t out[16]{};
        auto send = [&](size_t offset) {
            consumed = 99;
            const size_t left = queue.size() - offset;
            return link.transmitQueued(queue.data() + offset, left, left, consumed);
        };
        for (unsigned i = 0; i < 128; ++i) {
            assert(link.transmit(nullptr, 0) == Tx::Idle && link.delayMs() == UINT32_MAX);
            ++r.clock.now;
        }
        assert(!b.polls && !b.starts && !b.us);
        for (unsigned i = 1; i <= 10; ++i) {
            assert(send(0) == Tx::Waiting && !consumed && link.delayMs() == 100);
            r.clock.now += 99;
            assert(send(0) == Tx::Waiting && !consumed && link.delayMs() == 1 && b.starts == i);
            ++r.clock.now;
            assert(!link.delayMs());
        }
        assert(b.tx == Bytes(10, 0xfd));
        if (mode == 0) {
            assert(send(0) == Tx::Failed && !consumed && link.delayMs() == UINT32_MAX);
            r.feed({0xfc}); // late ACK cannot reopen a failed link
            assert(link.receivePacket(out, sizeof(out), used) == P::Failed && !used);
            assert(send(0) == Tx::Failed && !consumed && !b.polls && b.starts == 10 && !b.us);
            continue;
        }
        r.feed({0xfc});
        assert(link.receivePacket(out, sizeof(out), used) == P::Progress && !used);
        assert(send(0) == Tx::Sent && consumed == 4 && link.delayMs() == 2000);
        ++r.clock.now;
        b.stall = mode == 1;
        const auto second = send(4);
        Bytes expected(10, 0xfd);
        expected.insert(expected.end(), queue.begin(), queue.end());
        assert(b.tx == expected && b.starts == 12);
        if (b.stall) {
            // All bytes reached the synthetic FIFO, but CMD_DONE never arrived.
            assert(second == Tx::Failed && !consumed && b.us == 23);
            b.stall = false;
            assert(send(4) == Tx::Failed && !consumed && b.tx == expected && b.starts == 12);
            continue;
        }
        assert(second == Tx::Sent && consumed == acl.size() && link.delayMs() == 2000);
        r.feed(event);
        r.feed(acl);
        assert(link.receivePacket(out, sizeof(out), used) == P::Event && Bytes(out, out + used) == event);
        const unsigned polls = b.polls;
        used = 0;
        assert(link.receivePacket(out, sizeof(out), used) == P::Acl && Bytes(out, out + used) == acl);
        assert(b.polls == polls && b.head == b.rx.size() && b.tx == expected && !b.us);
        r.clock.now += 1999;
        assert(link.transmit(nullptr, 0) == Tx::Idle && link.delayMs() == 1);
        ++r.clock.now;
        assert(link.transmit(nullptr, 0) == Tx::Idle && link.delayMs() == UINT32_MAX);
        expected.push_back(0xfe);
        assert(b.tx == expected);
        // The prior successful wake used all ten attempts. A new one starts fresh.
        assert(send(0) == Tx::Waiting && !consumed && link.delayMs() == 100);
        r.clock.now += 100;
        assert(send(0) == Tx::Waiting && !consumed && link.ibs().wakeIndsSent == 12);
        expected.insert(expected.end(), {0xfd, 0xfd});
        assert(b.tx == expected && !b.us);
    }
    std::puts("IBS queued deadline: late ACK, ambiguous second TX, two frames and fresh wake passed");
}

int main() {
    crossing();
    fragmented();
    stalledConsumer();
    faults();
    queuedWakeDeadline();
    std::printf("IBS crossing, deadlines and terminal faults passed; sizeof(Link)=%zu\n", sizeof(Link));
}
