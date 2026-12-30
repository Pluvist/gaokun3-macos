// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host-only. The register bus and time are synthetic. H4, IBS and FIFO are real.
#include "rbt_bus.h"
#include "GaokunBtIbs.h"

using namespace rbt;
struct Time {
    uint64_t ms = 0;
    uint64_t nowMs() const { return ms; }
};
using Link = Wcn6855IbsLink<Uart, Time>;
using Tx = Link::Tx;
using Rx = Link::Rx;
const Bytes reset{1, 3, 12, 0};
const Bytes done{4, 14, 4, 1, 3, 12, 0};
const Bytes acl{2, 1, 0x20, 7, 0, 3, 0, 0x40, 0, 0xfc, 0xfd, 0xfe};

static void append(Bytes &a, const Bytes &b) { a.insert(a.end(), b.begin(), b.end()); }
struct Rig {
    Bus bus;
    Uart uart{bus, 23};
    Time time;
    Link link{uart, time};
    Rig() { assert(!uart.initFifo()); }
};

#ifdef KBTLINK_BASELINE
int main() {
    Rig r;
    Bytes queue = reset;
    assert(r.link.transmit(queue.data(), 2) == Tx::Invalid && !r.bus.starts);
    assert(r.link.transmit(queue.data(), queue.size()) == Tx::Waiting);
    append(queue, acl);
    r.time.ms = 100;
    assert(r.link.transmit(queue.data(), queue.size()) == Tx::Invalid);
    assert(r.link.delayMs() == 0 && r.bus.tx == Bytes{0xfd});
    r.bus.rx = {0xfc};
    size_t n;
    assert(r.link.receive(nullptr, 0, n) == Rx::Progress && !n);
    assert(r.link.transmit(queue.data(), queue.size()) == Tx::Invalid);
    assert(r.bus.tx == Bytes{0xfd});
    std::printf("exact-frame API: short and coalesced buffers rejected, retries=0, H4 sent=0, link=%zu B\n",
                sizeof(Link));
}
#else
static void mixed() {
    // The host queue grows while the controller wakes. The incoming asynchronous
    // event and ACL both contain IBS values and precede the genuine WAKE_ACK.
    const Bytes async{4, 0xff, 3, 0xfc, 0xfd, 0xfe};
    const Bytes vendor{1, 0x01, 0xfc, 3, 0xfe, 0xfc, 0xfd};
    const Bytes response{4, 14, 4, 1, 1, 0xfc, 0};
    Bytes host = reset;
    append(host, acl);
    append(host, vendor);
    Bytes rx{0xfd};
    append(rx, async);
    append(rx, acl);
    append(rx, {0xfe, 0xfc});
    Bytes replies{0xfd};
    append(replies, done);
    append(replies, acl);
    append(replies, response);
    append(replies, {0xfe});
    Bytes expectedIn = async;
    for (const auto *p : {&acl, &done, &acl, &response}) append(expectedIn, *p);
    Bytes expectedOut{0xfd, 0xfd, 0xfc};
    append(expectedOut, host);
    append(expectedOut, {0xfc, 0xfe});
    unsigned cases = 0;
    for (size_t cut = 0; cut <= host.size(); ++cut)
    for (size_t split = 0; split <= rx.size(); ++split)
    for (size_t room = 1; room <= replies.size(); ++room) {
        Rig r;
        auto &l = r.link;
        size_t released = 99;
        auto send = [&](size_t used) {
            return l.transmitQueued(host.data(), used, host.size(), released);
        };
        assert(send(cut) == (cut < reset.size() ? Tx::Idle : Tx::Waiting) && !released);
        assert(r.bus.starts == (cut < reset.size() ? 0u : 1u));
        assert(send(host.size()) == Tx::Waiting && !released && l.delayMs() == 100);
        r.time.ms = 100;
        assert(send(host.size()) == Tx::Waiting && !released && l.delayMs() == 100);
        assert(r.bus.tx == Bytes({0xfd, 0xfd}));
        Bytes delivered;
        auto drain = [&](const Bytes &bytes) {
            append(r.bus.rx, bytes);
            uint8_t out[64];
            for (;;) {
                size_t n;
                Rx result = l.receive(nullptr, 0, n);
                assert(!n && result != Rx::Failed);
                if (result == Rx::Idle) break;
                if (result == Rx::NeedSpace) {
                    result = l.receive(out, room, n);
                    assert((result == Rx::NeedSpace || result == Rx::Progress) && n && n <= room);
                    delivered.insert(delivered.end(), out, out + n);
                }
                if (l.ibs().txState == IbsState::Waking)
                    assert(send(host.size()) == Tx::Waiting && !released && !l.ibs().wakeAcksRecv);
            }
        };
        drain(Bytes(rx.begin(), rx.begin() + split));
        assert(l.ibs().wakeAcksRecv == (split == rx.size() ? 1u : 0u));
        drain(Bytes(rx.begin() + split, rx.end()));
        assert(l.ibs().wakeAcksRecv == 1 && l.ibs().wakeIndsSent == 2);
        size_t offset = 0;
        for (size_t frame : {reset.size(), acl.size(), vendor.size()}) {
            const size_t n = host.size() - offset;
            assert(l.transmitQueued(host.data() + offset, n, n, released) == Tx::Sent);
            assert(frame == released);
            offset += released;
        }
        assert(offset == host.size() && l.delayMs() == 2000);
        drain(replies);
        r.time.ms += 2000;
        assert(send(2) == Tx::Idle && !released && l.delayMs() == UINT32_MAX);
        assert(l.ibs().sleepIndsRecv == 2 && l.ibs().rxState == IbsState::Asleep);
        assert(delivered == expectedIn && r.bus.tx == expectedOut && !r.bus.us);
        ++cases;
    }
    std::printf("mixed H4/IBS: %u split/pressure cases, 3 host frames, 5 incoming frames, 1 retry each\n",
                cases);
}

static void limits() {
    Rig r;
    size_t n = 9;
    auto &l = r.link;
    assert(l.transmitQueued(nullptr, 0, 0, n) == Tx::Idle && !n);
    assert(l.transmitQueued(nullptr, 1, 1, n) == Tx::Invalid && !n);
    assert(l.transmitQueued(acl.data(), 6, 5, n) == Tx::Invalid && !n);
    assert(l.transmitQueued(acl.data(), 1, 4, n) == Tx::Invalid && !n);
    assert(l.transmitQueued(acl.data(), 5, acl.size() - 1, n) == Tx::Invalid && !n);
    for (uint8_t byte : {0, 4, 6, 0xfc, 0xfd, 0xfe, 0xff})
        assert(l.transmitQueued(&byte, 1, 1, n) == Tx::Invalid && !n);
    assert(l.transmitQueued(done.data(), done.size(), done.size(), n) == Tx::Invalid && !n);
    assert(!r.bus.starts);
    for (size_t i = 1; i < acl.size(); ++i)
        assert(l.transmitQueued(acl.data(), i, acl.size(), n) == Tx::Idle && !n && !r.bus.starts);
    assert(l.transmitQueued(acl.data(), acl.size(), acl.size(), n) == Tx::Waiting && !n);
    r.bus.rx = {0xfc};
    assert(l.receive(nullptr, 0, n) == Rx::Progress && !n);
    r.bus.stall = true; // Bytes may reach the wire even though completion times out.
    assert(l.transmitQueued(acl.data(), acl.size(), acl.size(), n) == Tx::Failed && !n);
    assert(r.bus.starts == 2 && r.bus.tx.size() == 1 + acl.size());
    r.bus.stall = false;
    assert(l.transmitQueued(acl.data(), acl.size(), acl.size(), n) == Tx::Failed && !n);
    assert(r.bus.starts == 2 && l.delayMs() == UINT32_MAX);
    std::printf("invalid, incomplete, unbufferable, and ambiguous writes passed, link=%zu B\n", sizeof(Link));
}

// Only the register bus is scripted. Limit the second long ACL to one
// FIFO word of credit per read so every proper word prefix is reachable.
struct BurstBus : Bus {
    unsigned stop = 0, completeAt = 0;
    uint32_t read(uint32_t reg) {
        if (reg == kMIrqStatus && !left && us < completeAt) return 0;
        if (reg == kTxFifoStatus && stop)
            return txLen - left >= stop ? 16u : 15u;
        return Bus::read(reg);
    }
};

static void burst() {
    using Port = GeniUart2Transport<BurstBus>;
    using Active = Wcn6855IbsLink<Port, Time>;
    using Send = Active::Tx;
    using Read = Active::Rx;
    Bytes big{2, 1, 0x20, 0xfd, 3}; // 1021 bytes, including IBS values.
    for (unsigned i = 0; i < 1021; ++i) big.push_back(uint8_t(0xfc + i % 3));
    Bytes host = reset;
    append(host, big);
    append(host, big);
    append(host, reset);
    assert(host.size() > 2048);
    unsigned failures = 0;
    // 0 succeeds exactly at the last poll, 1 completes one us too late.
    // Subsequent cases stop after 4, 8, ... 1024 bytes of the second ACL.
    for (unsigned scenario = 0; scenario <= 257; ++scenario) {
        BurstBus b;
        Port port(b, 23);
        Time t;
        Active l(port, t);
        assert(!port.initFifo());
        size_t released = 0, off = 0;
        auto send = [&](size_t end) {
            const auto s = l.transmitQueued(host.data() + off, end - off, host.size() - off, released);
            if (s == Send::Sent) off += released;
            else assert(!released);
            return s;
        };
        assert(send(2048) == Send::Waiting);
        b.rx = {0xfd, 0xfc};
        size_t n;
        assert(l.receive(nullptr, 0, n) == Read::Progress && !n);
        assert(send(2048) == Send::Sent && released == reset.size());
        assert(send(2048) == Send::Sent && released == big.size());
        assert(send(2048) == Send::Idle && off == reset.size() + big.size());
        // A fragmented, late Command Complete follows a full incoming ACL.
        // Its H4 bytes are forwarded to the host, never treated as a TX ack.
        append(b.rx, big);
        append(b.rx, {0xfe, 0xfd, 4, 14});
        Bytes received;
        auto drain = [&] {
            uint8_t out[7];
            for (;;) {
                const auto s = l.receive(out, sizeof(out), n);
                if (s == Read::Idle) break;
                assert(s == Read::Progress || s == Read::NeedSpace);
                received.insert(received.end(), out, out + n);
            }
        };
        drain();
        assert(received.size() == big.size() + 2);
        t.ms = 1999;
        b.rx.insert(b.rx.end(), done.begin() + 2, done.end());
        b.rx.push_back(0xfe);
        drain();
        Bytes expectedRx = big;
        append(expectedRx, done);
        assert(received == expectedRx && l.delayMs() == 1 && b.us == 0);
        Bytes expectedTx{0xfd, 0xfc};
        append(expectedTx, reset);
        append(expectedTx, big);
        append(expectedTx, {0xfc});
        assert(b.tx == expectedTx);
        if (scenario < 2) b.completeAt = 23 + scenario;
        else b.stop = 4 * (scenario - 1);
        const auto status = send(host.size());
        assert(b.us == 23);
        const size_t written = b.stop ? b.stop : big.size();
        expectedTx.insert(expectedTx.end(), big.begin(), big.begin() + written);
        assert(b.tx == expectedTx);
        if (!scenario) {
            assert(status == Send::Sent && released == big.size() && l.delayMs() == 2000);
            assert(send(host.size()) == Send::Sent && off == host.size());
            append(expectedTx, reset);
            assert(b.tx == expectedTx);
            continue;
        }
        assert(status == Send::Failed && off == reset.size() + big.size());
        // Remove the stall, let completion arrive, and inject a fresh ACK.
        // Terminal means no re-send, no following command and no RX service.
        const auto starts = b.starts, polls = b.polls;
        b.stop = 0;
        b.delayUs(1);
        b.rx.push_back(0xfc);
        assert(send(host.size()) == Send::Failed && l.delayMs() == UINT32_MAX);
        assert(l.receive(nullptr, 0, n) == Read::Failed && !n);
        assert(b.starts == starts && b.polls == polls && b.tx == expectedTx);
        ++failures;
    }
    assert(failures == 257);
    std::printf("2060-byte burst: 23 us pass, 24 us fail, 256 partial FIFO stalls, zero replay\n");
}

int main() { mixed(); limits(); burst(); }
#endif
