// SPDX-License-Identifier: BSD-2-Clause-Patent
// C++17 synthetic H4 transactions. No board, firmware or OS service needed.
#include "GaokunBtQca.h"
#include <cassert>
#include <cstdio>
#include <vector>

namespace {
using namespace gaokun::bt;
using Bytes = std::vector<uint8_t>;
const Bytes fc48{4, 14, 4, 1, 0x48, 0xfc, 1}, vendor{4, 255, 2, 0x92, 1};
const Bytes rom{4, 14, 18, 1, 0, 0xfc, 0, 0x19, 0, 0x13, 0, 0, 0,
                0xe6, 0x38, 1, 2, 0x11, 0x12, 0x0c, 0x40};
const Bytes version{4, 14, 12, 1, 1, 16, 0, 12, 0x34, 0x12, 12, 29, 0, 1, 0};
const Bytes features{4, 14, 12, 1, 3, 16, 0, 0, 0, 0, 0, 64, 0, 0, 0};
const Bytes buffers{4, 14, 11, 1, 5, 16, 0, 0xfd, 3, 0, 8, 0, 0, 0};
unsigned waits;
void pauseMs(unsigned n) { assert(n == 1); ++waits; }

struct Port {
    Bytes rx;
    std::vector<Bytes> tx;
    size_t pos = 0;
    unsigned changes = 0;
    unsigned pulse = 0, polls = 0;
    bool switchOk = true;
    void queue(const Bytes &b) { rx.insert(rx.end(), b.begin(), b.end()); }
    bool pendingRx() { return pulse ? ++polls == pulse : pos < rx.size(); }
    bool readBytes(uint8_t *p, size_t n) {
        if (n > rx.size() - pos) return false;
        memcpy(p, rx.data() + pos, n);
        pos += n;
        return true;
    }
    bool writeBytes(const uint8_t *p, size_t n) { tx.emplace_back(p, p+n); return true; }
    bool changeRate(const uint8_t *p, size_t n, void (*wait)(unsigned)) {
        assert(wait == pauseMs && Bytes(p, p+n) == Bytes({1, 0x48, 0xfc, 1, 14}));
        ++changes;
        return switchOk;
    }
};
using Driver = Wcn6855BtDriver<Port>;

void stopped(Port &p, Driver &d) {
    const auto writes = p.tx.size(), pos = p.pos;
    unsigned changes = p.changes, event = 1;
    p.queue(rom);
    assert(d.setOperatingBaud(pauseMs, event) == BtStatus::UartError && !event);
    assert(d.hciReset() == BtStatus::UartError);
    assert(p.tx.size() == writes && p.changes == changes && p.pos == pos);
}

void speed() {
    // A single readiness indication must lead to a read, even on the last poll.
    for (unsigned poll : {1, 100, 101}) {
        Port p;
        Driver d(p);
        p.pulse = poll;
        p.queue({4, 0x10, 1, 0xfd});
        unsigned event = 0;
        waits = 0;
        assert(d.setOperatingBaud(pauseMs, event) == BtStatus::BadResponse);
        assert(event == 0x1001 && p.polls == poll && waits == poll - 1 && p.pos == 4);
        stopped(p, d);
    }
    for (auto reply : {fc48, vendor, Bytes{}}) {
        for (bool late : {false, true}) {
            Port p;
            Driver d(p);
            unsigned event = 1;
            assert(d.setOperatingBaud(nullptr, event) == BtStatus::BaudSwitchFailed && !event);
            d.ibs().enterTxSleep();
            assert(d.setOperatingBaud(pauseMs, event) == BtStatus::UartError && !p.changes);
            p.queue({0xfd, 0xfc});
            if (!late) p.queue(reply);
            waits = 0;
            assert(d.setOperatingBaud(pauseMs, event) == BtStatus::Ok && p.changes == 1);
            assert((p.tx == std::vector<Bytes>{{0xfd}, {0xfd}, {0xfc}}));
            assert(event == (late || reply.empty() ? 0u : reply == fc48 ? 0x0148fc01u : 0xff02u));
            assert(waits == (late || reply.empty() ? 100u : 0u));
            if (late) p.queue(reply);
            p.queue(rom);
            QcaSocVersion v;
            assert(d.probeSocVersion(v) == BtStatus::Ok && v.romVer == 0x201 && !p.pendingRx());
        }
    }
    for (auto bad : {Bytes{}, Bytes{4, 16, 1, 0}, Bytes{4, 14, 4, 1, 0x48, 0xfc, 2},
                     Bytes{4, 14, 4, 0, 0x48, 0xfc, 1}, Bytes{0x92}, Bytes{4, 255, 0}}) {
        Port p;
        Driver d(p);
        p.switchOk = !bad.empty();
        p.queue(bad);
        unsigned event;
        assert(d.setOperatingBaud(pauseMs, event) != BtStatus::Ok);
        stopped(p, d);
    }
    for (size_t n = 1; n < fc48.size(); ++n) {
        Port p;
        Driver d(p);
        p.rx.assign(fc48.begin(), fc48.begin()+n);
        unsigned event;
        assert(d.setOperatingBaud(pauseMs, event) == BtStatus::BadResponse);
        stopped(p, d);
    }
    for (const auto &bad : {Bytes{4, 14, 4, 1, 0x48, 0xfc, 2}, Bytes{4, 255, 1, 3},
                           Bytes{4, 14, 3, 1, 0x48, 0xfc}, Bytes{4, 14, 5, 1, 0x48, 0xfc, 0, 0}}) {
        Port p;
        Driver d(p);
        unsigned event;
        assert(d.setOperatingBaud(pauseMs, event) == BtStatus::Ok && !event);
        p.queue(bad);
        p.queue(rom);
        QcaSocVersion v;
        assert(d.probeSocVersion(v) == BtStatus::BaudSwitchFailed && p.pos == bad.size());
        stopped(p, d);
    }
}

void inspect() {
    Port p;
    Driver d(p);
    LocalInfo info;
    LocalEvents events;
    p.queue(version);
    p.queue(features);
    p.queue(buffers);
    assert(d.inspectLocal(info, &events) == BtStatus::Ok && info.completed == 3);
    assert(sizeof(events.data) == p.rx.size() && !memcmp(events.data, p.rx.data(), p.rx.size()));
    assert(info.aclBytes == 1021 && info.aclPackets == 8 && info.le && info.classic);
    assert(d.inspectNext(info, &events) == BtStatus::BadResponse && p.tx.size() == 3);
    p.queue(version);
    p.queue(features);
    p.queue(buffers);
    p.rx[p.rx.size() - 4] = 0;
    assert(d.inspectLocal(info, &events) == BtStatus::BadResponse && info.completed == 3);
    assert(!info.aclPackets && !memcmp(events.data, p.rx.data()+sizeof(events.data), sizeof(events.data)));
    p.queue(version);
    p.queue({4, 14, 4, 1, 3, 16, 7});
    assert(d.inspectLocal(info, &events) == BtStatus::BadResponse);
    assert(info.completed == 1 && info.status == 7 && info.opcode == 0x1003);
    for (size_t i = 15; i < sizeof(events.data); ++i) assert(!events.data[i]);
    p.queue({4, 16, 1, 0xfd});
    p.queue(features);
    assert(d.inspectNext(info, &events) == BtStatus::BadResponse);
    stopped(p, d);
    for (size_t cut = 0; cut < sizeof(events.data); ++cut) {
        Port q;
        Driver other(q);
        q.rx.assign(p.rx.begin(), p.rx.begin()+cut);
        assert(other.inspectLocal(info, &events) == BtStatus::UartError);
        assert(info.completed == cut / 15);
        stopped(q, other);
    }
}

void segments() {
    for (uint8_t type : {1, 2, 4}) {
        Bytes b(28);
        b[0] = type;
        b[1] = 24;
        b[4] = 2;
        b[14] = 1;
        Port p;
        Driver d(p);
        uint32_t sent = 99;
        assert(d.downloadTlvImage(b.data(), b.size(), sent, pauseMs, 14) == BtStatus::InvalidArg);
        if (type != 2)
            assert(d.downloadTlvImage(b.data(), b.size(), sent, pauseMs) == BtStatus::InvalidArg);
        assert(!sent && p.tx.empty());
    }
    for (size_t slot : {242, 243, 244, 971}) {
        Bytes image(4 * 243);
        image[0] = 2;
        image[1] = uint8_t(image.size()-4);
        image[2] = uint8_t((image.size()-4) >> 8);
        auto expected = image;
        Port p;
        Driver d(p);
        uint32_t sent = 99;
        for (size_t bad : {size_t(3), image.size(), SIZE_MAX}) {
            assert(d.downloadTlvImage(image.data(), image.size(), sent, pauseMs, bad) == BtStatus::InvalidArg);
            assert(!sent && p.tx.empty());
        }
        for (unsigned i = 0; i < 4; ++i) p.queue({4, 14, 5, 1, 0, 0xfc, 0, 0x1e});
        waits = 0;
        assert(d.downloadTlvImage(image.data(), image.size(), sent, pauseMs, slot) == BtStatus::Ok);
        assert(waits == 1 && sent == 4 && p.tx.size() == 4 && image == expected);
        expected[slot] = 14;
        Bytes wire;
        for (const auto &packet : p.tx) wire.insert(wire.end(), packet.begin()+6, packet.end());
        assert(wire == expected);
    }
}
} // namespace

int main() {
    speed();
    inspect();
    segments();
    std::puts("wqca_host: callback, stop, local event capture, TLV boundaries passed");
}
