// SPDX-License-Identifier: BSD-2-Clause-Patent
// Synthetic register fixture. Only IBS control and ACL bytes go to the fixture.
#include "rbt_bus.h"
#include <GaokunBtIbs.h>
using namespace rbt;
struct Time { uint64_t ms = 0; uint64_t nowMs() const { return ms; } };
using Link = Wcn6855IbsLink<Uart, Time>;
using Driver = Wcn6855BtDriver<Uart>;
struct Rig {
    Bus bus;
    Uart port{bus, 23};
    Time time;
    Link link{port, time};
    Rig() { assert(!port.initFifo()); }
};

// Existing bt_hci_host.cpp fixtures. No command is issued.
const Bytes event{4, 14, 4, 1, 3, 12, 0};
const Bytes acl{2, 1, 0x20, 8, 0, 4, 0, 0x41, 0, 0xa1, 0xfc, 0xfd, 0xfe};
static void append(Bytes &v, const Bytes &more) { v.insert(v.end(), more.begin(), more.end()); }
static bool parseEvent(const uint8_t *p, size_t n) {
    const auto *result = gk_bt_hci_complete(p, n, kHciOpReset, 1);
    return result && !*result;
}
static bool parseAcl(const uint8_t *p, size_t n) {
    const uint8_t *report;
    size_t len;
    return Driver::extractHidpInputReport(p, n, 0x41, report, len) &&
           len == 3 && report == p + 10 && !memcmp(report, acl.data() + 10, len);
}

#ifndef LHCI_BASELINE
using P = Link::PacketRx;
using T = Link::Tx;
static void invalidAndFaults() {
    for (size_t cut = 1; cut < acl.size(); ++cut) {
        Rig r;
        r.bus.rx.assign(acl.begin(), acl.begin() + cut);
        uint8_t data[32];
        size_t used = 0;
        assert(r.link.receivePacket(data, sizeof(data), used) == P::Progress && used == cut);
        assert(r.link.receivePacket(data, sizeof(data), used) == P::Idle && used == cut);
        const auto polls = r.bus.polls;
        size_t wrong = used - 1;
        assert(r.link.receivePacket(data, sizeof(data), wrong) == P::Invalid);
        assert(r.link.receivePacket(nullptr, sizeof(data), used) == P::Invalid);
        assert(r.link.receivePacket(data, cut - 1, used) == P::Invalid);
        data[0] ^= 1;
        assert(r.link.receivePacket(data, sizeof(data), used) == P::Invalid);
        data[0] ^= 1;
        assert(used == cut && r.bus.polls == polls);
        r.bus.rx = acl;
        r.bus.faultOnPop = true;
        assert(r.link.receivePacket(data, sizeof(data), used) == P::Failed && !used);
        const auto stopped = r.bus.polls;
        r.bus.faultOnPop = false;
        assert(r.link.receivePacket(data, sizeof(data), used) == P::Failed && !used);
        assert(r.bus.polls == stopped && !r.bus.starts);
    }
    std::printf("invalid storage and latched RX faults at %zu partial prefixes passed\n", acl.size() - 1);
}

static void boundsAndDisconnect() {
    for (size_t cut = 0; cut <= acl.size(); ++cut) {
        Rig r;
        r.bus.rx = acl;
        append(r.bus.rx, event);
        append(r.bus.rx, {kIbsWakeInd});
        uint8_t data[32];
        size_t used = 0, n = 99;
        assert(r.link.receivePacket(data, cut, used) == (cut == acl.size() ? P::Acl : P::NeedSpace));
        assert(used == cut && !r.bus.starts);
        const auto polls = r.bus.polls;
        for (unsigned rep = 0; rep < 16; ++rep) {
            const auto s = r.link.receivePacket(data, cut, used);
            assert(s == (cut == acl.size() ? P::Invalid : P::NeedSpace));
            assert(used == cut && !r.bus.starts && r.bus.polls == polls);
        }
        r.link.close();
        assert(r.link.receivePacket(data, sizeof(data), used) == P::Failed && !used);
        assert(r.link.transmitQueued(acl.data(), acl.size(), acl.size(), n) == T::Failed && !n);
        assert(r.link.receive(data, sizeof(data), n) == Link::Rx::Failed && !n);
        assert(r.link.delayMs() == UINT32_MAX && !r.bus.starts && r.bus.polls == polls);
        Rig fresh;
        fresh.bus.rx = event;
        assert(fresh.link.receivePacket(data, sizeof(data), used) == P::Event);
        assert(parseEvent(data, used) && !fresh.bus.starts);
    }
    std::printf("disconnect at %zu offsets, stalled consumers and fresh links passed\n", acl.size() + 1);
}

static void lengths() {
    for (const Bytes &header : {Bytes{4, 0xff, 255}, Bytes{3, 1, 0, 255},
                                Bytes{5, 1, 0, 255, 255}, Bytes{2, 1, 0, 255, 255},
                                Bytes{4, 14, 0}, Bytes{3, 1, 0, 0},
                                Bytes{5, 1, 0, 0, 0xc0}, Bytes{2, 1, 0, 0, 0}}) {
        const P type = header[0] == 4 ? P::Event : header[0] == 3 ? P::Sco :
                       header[0] == 2 ? P::Acl : P::Iso;
        Bytes frame = header;
        const size_t body = header.size() == 5 ? (header[3] ? (header[0] == 2 ? 65535 : 16383) : 0)
                                               : header.back();
        frame.resize(frame.size() + body, kIbsWakeInd);
        Rig r;
        r.bus.rx = frame;
        append(r.bus.rx, {kIbsWakeInd, 0xff});
        Bytes storage(1);
        size_t used = 0;
        for (;;) {
            const auto status = r.link.receivePacket(storage.data(), storage.size(), used);
            if (status == type) break;
            assert(status == P::Progress || status == P::NeedSpace);
            if (status == P::NeedSpace) {
                assert(used == storage.size() && used < frame.size());
                storage.resize(used * 2 < frame.size() ? used * 2 : frame.size());
            }
        }
        assert(storage == frame && used == frame.size() && r.bus.tx == Bytes{kIbsWakeAck});
        used = 0;
        assert(r.link.receivePacket(storage.data(), storage.size(), used) == P::Failed && !used);
        assert(r.bus.tx == Bytes{kIbsWakeAck});
    }
    std::puts("all four types, empty and maximum wire bodies, growth and malformed next indicator passed");
}

static void queued() {
    for (unsigned fault = 0; fault < 3; ++fault) {
        Rig r;
        size_t n = 0, used = 0;
        uint8_t storage[32];
        auto send = [&] { return r.link.transmitQueued(acl.data(), acl.size(), acl.size(), n); };
        assert(send() == T::Waiting && !n);
        r.bus.rx = acl;
        append(r.bus.rx, event);
        append(r.bus.rx, {kIbsWakeAck});
        assert(r.link.receivePacket(storage, sizeof(storage), used) == P::Acl);
        assert(parseAcl(storage, used) && !r.link.ibs().wakeAcksRecv);
        r.time.ms = 100;
        assert(send() == T::Waiting && !n && r.bus.tx == Bytes(2, kIbsWakeInd));
        if (fault == 1) r.link.close();
        used = 0;
        const auto status = r.link.receivePacket(storage, sizeof(storage), used);
        if (fault == 1) assert(status == P::Failed && !used);
        else assert(status == P::Event && parseEvent(storage, used) && r.link.ibs().wakeAcksRecv == 1);
        r.bus.stall = fault == 2;
        assert(send() == (fault ? T::Failed : T::Sent));
        assert(n == (fault ? 0 : acl.size()));
        const auto starts = r.bus.starts;
        r.bus.stall = false;
        if (fault) assert(send() == T::Failed && !n && r.bus.starts == starts);
        Bytes expected(2, kIbsWakeInd);
        if (fault != 1) append(expected, acl);
        assert(r.bus.tx == expected);
    }
    std::puts("queued ACL, blocked ACK, deadline, close and ambiguous TX without replay passed");
}

static void lastWakeDeadline() {
    // First hold the ACK behind another H4 packet. Then repeat twice with
    // a directly adjacent ACK. Reuse the caller buffer across fresh links.
    uint8_t data[32];
    size_t held = 0;
    for (unsigned attempt = 0; attempt != 3; ++attempt) {
        Rig r;
        size_t n = 0;
        auto send = [&] { return r.link.transmitQueued(acl.data(), acl.size(), acl.size(), n); };
        r.bus.rx = event;
        append(r.bus.rx, {kIbsWakeAck}); // unsolicited, before this link has sent a wake
        if (held) {
            const auto polls = r.bus.polls;
            assert(r.link.receivePacket(data, sizeof(data), held) == P::Invalid);
            assert(r.bus.polls == polls && !r.bus.head && !r.bus.starts);
            held = 0;
        }
        assert(r.link.receivePacket(data, sizeof(data), held) == P::Event);
        assert(parseEvent(data, held) && !r.link.ibs().wakeAcksRecv);
        held = 0;
        for (unsigned i = 0; i < 10; ++i) {
            r.time.ms = i * 100;
            assert(send() == T::Waiting && !n && r.link.delayMs() == 100);
        }
        assert(r.bus.tx == Bytes(10, kIbsWakeInd));
        append(r.bus.rx, acl);
        if (!attempt) append(r.bus.rx, event);
        append(r.bus.rx, {kIbsWakeAck});
        if (attempt) append(r.bus.rx, event);
        r.time.ms = 999;
        assert(r.link.receivePacket(data, acl.size(), held) == P::Acl);
        assert(r.bus.head == r.bus.rx.size() && parseAcl(data, held));
        const auto polls = r.bus.polls;
        r.time.ms = 1000; // consumer still holds the ACL
        if (!attempt) {
            assert(!r.link.ibs().wakeAcksRecv && send() == T::Failed && !n);
            assert(r.bus.tx == Bytes(10, kIbsWakeInd));
        } else {
            assert(r.link.ibs().wakeAcksRecv == 1 && r.link.delayMs() == 1999);
            assert(send() == T::Sent && n == acl.size() && parseAcl(data, held));
            Bytes expected(10, kIbsWakeInd);
            append(expected, acl);
            assert(r.bus.tx == expected);
            held = 0;
            assert(r.link.receivePacket(data, sizeof(data), held) == P::Event);
            assert(parseEvent(data, held));
        }
        assert(r.bus.polls == polls);
        r.link.close();
    }
    std::puts("wake at 999 ms: blocked ACK timed out, two fresh repeats rejected stale buffers and sent once");
}

static void peerWakeFailure() {
    for (bool stall : {true, false}) {
        Rig r;
        r.bus.rx = acl;
        append(r.bus.rx, {kIbsWakeInd});
        r.bus.stall = stall;
        uint8_t data[32];
        size_t used = 0;
        const auto status = r.link.receivePacket(data, sizeof(data), used);
        assert(r.bus.tx == Bytes{kIbsWakeAck});
        if (stall) {
            assert(status == P::Failed && !used);
            r.bus.stall = false;
            assert(r.link.receivePacket(data, sizeof(data), used) == P::Failed && !used);
            assert(r.bus.starts == 1);
        } else assert(status == P::Acl && parseAcl(data, used));
    }
    std::puts("trailing peer wake: reply timeout withheld packet, clean repeat delivered once");
}
#endif

int main() {
    Bytes wire = event;
    append(wire, acl);
    unsigned events = 0, reports = 0;
    for (size_t cut = 0; cut <= wire.size(); ++cut) {
        Rig r;
        uint8_t data[32];
        size_t n = 0;
        for (size_t end : {cut, wire.size()}) {
            r.bus.rx.assign(wire.begin(), wire.begin() + end);
            for (;;) {
#ifdef LHCI_BASELINE
                const auto s = r.link.receive(data, sizeof(data), n);
                if (s == Link::Rx::Idle) break;
                assert(s == Link::Rx::Progress);
                events += parseEvent(data, n);
                reports += parseAcl(data, n);
#else
                const auto s = r.link.receivePacket(data, sizeof(data), n);
                if (s == P::Idle) break;
                if (s == P::Progress) continue;
                if (s == P::Event) { assert(parseEvent(data, n)); ++events; }
                else { assert(s == P::Acl && parseAcl(data, n)); ++reports; }
                n = 0;
#endif
            }
        }
        assert(!r.bus.starts && r.bus.us == 0);
    }
    std::printf("%zu splits, exact parsers accepted %u events and %u ACL reports, link %zu bytes\n",
                wire.size() + 1, events, reports, sizeof(Link));
#ifdef LHCI_BASELINE
    assert(events == 1 && reports == 1);
#else
    assert(events == wire.size() + 1 && reports == events);
    invalidAndFaults();
    boundsAndDisconnect();
    lengths();
    queued();
    lastWakeDeadline();
    peerWakeFailure();
#endif
}
