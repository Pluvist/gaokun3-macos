// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host fixture only. All simulated responses live here.
#include "DotSession.h"
#include <cassert>
#include <cstdio>
#include <cstring>

namespace {
using namespace dot_session;
constexpr size_t tile = checked_dot::kTile;
constexpr gkcdsp::Application app{47, 0x321, 5}; // fixture values only
constexpr auto scalar = dnk::describe(false);
constexpr auto hvx = dnk::describe(true);
uint64_t readLE(const uint8_t *p, unsigned n = 8) {
    uint64_t v = 0;
    while (n) v = v * 256 + p[--n];
    return v;
}
void writeLE(uint8_t *p, uint64_t v, unsigned n = 8) {
    for (unsigned i = 0; i < n; ++i) p[i] = uint8_t(v >> (8 * i));
}
bool same(Call a, Call b) {
    return a.context == b.context && a.ticket.epoch == b.ticket.epoch &&
           a.ticket.sequence == b.ticket.sequence;
}

struct Fixture final : Backend {
    DotSession s{*this, app, 20};
    bool available = true, accepted = true, quiet = false;
    unsigned sends = 0, stops = 0, receives = 0;
    Proof proof{true, true, Profile::PackedDot4V1,
                {9, 2, 2, {tile, tile, sizeof(scalar), tile}},
                {449, true, true, 68, 0, 0, false, {scalar.bytes, sizeof(scalar)}}};
    Call live{};
    uint8_t packet[16]{}, a[32 * tile]{}, b[32 * tile]{}, page[16385]{};
    Receipt next{};
    Fixture() {
        for (size_t i = 0; i < sizeof(a); ++i) {
            a[i] = uint8_t(128 + i);
            b[i] = uint8_t(127 - i);
        }
    }
    bool attest(gkcdsp::Application candidate, uint64_t epoch, Proof &p) noexcept override {
        p = proof;
        return available && epoch && app.client == candidate.client &&
               app.module == candidate.module && app.slot == candidate.slot;
    }
    bool send(Call k, gkcdsp::Bytes msg, gkcdsp::Buffer control) noexcept override {
        ++sends;
        live = k;
        assert(k.context && k.ticket.sequence && k.ticket.epoch);
        assert(msg.size == 40 && readLE(msg.data, 4) == 47 && readLE(msg.data + 4, 4) == 17);
        assert(readLE(msg.data + 8) == k.context && (k.context & 0xffff) == 0x501);
        assert(readLE(msg.data + 16, 4) == app.module && readLE(msg.data + 20, 4) == 0x09020200);
        assert(!readLE(msg.data + 24) && readLE(msg.data + 32) == control.size);
        assert(control.data == page && control.size == (length() == tile * 32 ? 16384u : 4096u));
        for (unsigned i = 0; i < 4; ++i) {
            assert(readLE(page + 16 * i + 8) == proof.method.lengths[i]);
            const auto off = readLE(page + 16 * i);
            assert(off % tile == 0 && off + proof.method.lengths[i] <= control.size);
        }
        next = {};
        return accepted;
    }
    Receipt receive(Call k) noexcept override {
        assert(same(k, live));
        ++receives;
        return next;
    }
    void stop(Call k) noexcept override {
        assert(same(k, live));
        ++stops;
    }
    bool drained(Call k) noexcept override {
        assert(same(k, live));
        return quiet;
    }
    size_t length() const { return proof.method.lengths[0]; }
    uint8_t *arg(unsigned i) { return page + readLE(page + 16 * i); }
    void frame(int32_t rc = 0) {
        writeLE(packet, live.context);
        writeLE(packet + 8, uint32_t(rc));
        next = {Event::Reply, live, {packet, 12}};
    }
    void reply(int32_t rc = 0) {
        frame(rc);
        if (rc) return;
        std::memcpy(arg(2), proof.caps.descriptor.data, sizeof(scalar));
        next.descriptorBytes = sizeof(scalar);
        next.sumsBytes = length();
        for (size_t i = 0; i < length(); i += 4) {
            int32_t sum = 0;
            for (unsigned j = 0; j < 4; ++j)
                sum += int8_t(arg(0)[i + j]) * int8_t(arg(1)[i + j]);
            writeLE(arg(3) + i, uint32_t(sum), 4);
        }
    }
    Submission start(uint64_t now = 11, uint64_t deadline = 30, size_t cap = 16384) {
        return s.begin(17, {a,length()}, {b,length()}, {page,cap}, now, deadline);
    }
    Ticket ready() {
        assert(s.attach(21, 10) == Status::Ready);
        const auto sub = start();
        assert(sub.status == Status::Pending && sub.ticket.epoch == 21 && sub.ticket.sequence == 1);
        return sub.ticket;
    }
};

void evidence() {
    Fixture f;
    auto &s = f.s;
    auto &p = f.proof;
    const auto good = p;
    assert(f.start().status == Status::Unavailable);
    f.available = false;
    assert(s.attach(21, 10) == Status::Unavailable);
    f.available = true;
    DotSession other(f, {47, 0x322, 5}, 20);
    assert(other.attach(21, 10) == Status::Unavailable);
    assert(s.attach(20, 10) == Status::Stale);
    const auto reject = [&] {
        assert(s.attach(21, 10) == Status::Unsupported);
        assert(f.start().status == Status::Unavailable && !f.sends && !s.result().data);
        p = good;
    };
    p.ordinarySession = false; reject();
    p.ownedModule = false; reject();
    p.profile = Profile::Unknown; reject();
    p.profile = static_cast<Profile>(99); reject();
    p.method.number = 32; reject();
    p.method.inputs = 3; reject();
    p.method.outputs = 1; reject();
    p.method.lengths[0] = 0; reject();
    p.method.lengths[0] = p.method.lengths[1] = p.method.lengths[3] = tile + 1; reject();
    p.method.lengths[0] = p.method.lengths[1] = p.method.lengths[3] = tile * 33; reject();
    p.method.lengths[1] = 1; reject();
    p.method.lengths[2] = 0; reject();
    p.method.lengths[3] = SIZE_MAX; reject();
    p.caps.local = false; reject();
    p.caps.socId = 0; reject();
    p.caps.applicationCdsp = false; reject();
    p.caps.arch = 73; reject();
    p.caps.descriptor = {}; reject();
    p.caps.descriptor = {hvx.bytes, sizeof(hvx)}; reject();
    assert(s.attach(21, 10) == Status::Ready && s.attach(22, 10) == Status::Busy);
    assert(f.start(11, 11).status == Status::TimedOut);
    assert(f.start(11, 30, 4095).status == Status::InvalidInput);
    assert(s.begin(17, {f.a,tile - 1}, {f.b,tile}, {f.page,4096}, 11, 30).status == Status::InvalidInput);
    assert(s.begin(17, {f.page,tile}, {f.b,tile}, {f.page,4096}, 11, 30).status == Status::InvalidInput);
    assert(s.begin(17, {f.a,tile}, {f.b,tile},
        {reinterpret_cast<uint8_t *>(&s),sizeof(s)}, 11, 30).status == Status::InvalidInput);
    assert(!f.sends && !f.stops && !s.draining());
    assert(f.start().status == Status::Pending);
    f.reply();
    assert(s.poll(12) == Status::Verified);
    assert(f.start(12, 12).status == Status::TimedOut && !s.result().data);
}

void successAndReplay(bool vector) {
    Fixture f;
    auto &s = f.s;
    if (vector) {
        f.proof.caps = {449, true, true, 68, 68, 128, true, {hvx.bytes, sizeof(hvx)}};
        auto &m = f.proof.method;
        m.lengths[0] = m.lengths[1] = m.lengths[3] = tile * 32;
    }
    const auto n = f.length();
    f.page[16384] = 0x5a;
    const auto ticket = f.ready();
    assert(!s.result().data && s.poll(11) == Status::Pending && !s.drain());
    assert(f.start().status == Status::Busy && f.sends == 1);
    assert(s.cancel({ticket.epoch + 1,ticket.sequence}, 11) == Status::Stale);
    assert(s.cancel({ticket.epoch,ticket.sequence + 1}, 11) == Status::Stale && !f.stops);
    std::memset(f.a, 0, n);
    std::memset(f.b, 0, n);
    f.reply();
    const auto original = f.next;
    ++f.next.call.ticket.epoch;
    assert(s.poll(12) == Status::Stale);
    f.next = original;
    ++f.next.call.ticket.sequence;
    assert(s.poll(12) == Status::Stale);
    f.next = original;
    ++f.next.call.context;
    assert(s.poll(12) == Status::Stale);
    f.next = original;
    f.packet[0] ^= 1;
    assert(s.poll(12) == Status::Stale);
    f.packet[0] ^= 1;
    f.next.reply.size = 11;
    assert(s.poll(12) == Status::InvalidReply);
    f.next.reply = {f.page,12};
    assert(s.poll(12) == Status::InvalidReply);
    f.next.reply = {f.packet,16};
    f.packet[15] = 1;
    assert(s.poll(12) == Status::InvalidReply && s.pending() && !s.result().data);
    f.packet[15] = 0;
    assert(s.poll(29) == Status::Verified && !s.pending());
    const auto result = s.result();
    assert(result.size == n && std::memcmp(result.data, f.arg(3), n) == 0);
    assert(readLE(result.data, 4) == uint32_t(-128*127 - 127*126 - 126*125 - 125*124));
    assert(f.page[16384] == 0x5a && !f.stops);
    const auto count = f.receives;
    assert(s.poll(29) == Status::Ready && f.receives == count);
    assert(f.start(30, 50).status == Status::Pending && !s.result().data);
    assert(!same(f.live, original.call));
    f.next = original;
    assert(s.poll(31) == Status::Stale);
    f.reply();
    f.arg(3)[n - 1] ^= 1;
    assert(s.poll(32) == Status::Mismatch && !s.result().data);
    assert(s.poll(32) == Status::Ready && !s.draining());
}

void terminalErrors() {
    Fixture f;
    f.ready();
    auto &s = f.s;
    f.reply(-25);
    assert(s.poll(12) == Status::Failed);
    assert(f.start(12).status == Status::Pending);
    f.reply();
    f.arg(2)[7] = 128;
    assert(s.poll(13) == Status::InvalidReply && !s.result().data);
    assert(f.start(13).status == Status::Pending);
    f.reply();
    f.page[0] ^= 1;
    assert(s.poll(14) == Status::InvalidReply && !s.pending() && !s.result().data);
    assert(s.poll(15) == Status::Ready && !f.stops && !s.draining());
}

void drainPaths() {
    for (int which = 0; which < 8; ++which) {
        Fixture f;
        auto &s = f.s;
        f.accepted = which != 7;
        assert(s.attach(21, 10) == Status::Ready);
        const auto sub = f.start();
        const auto old = f.live;
        f.reply();
        switch (which) {
        case 0: assert(s.cancel(sub.ticket, 12) == Status::Cancelled); break;
        case 1: assert(s.poll(30) == Status::TimedOut && !f.receives); break;
        case 2: assert(f.start(30, 50).status == Status::TimedOut); break;
        case 3: assert(s.poll(9) == Status::ClockError); break;
        case 4: f.next.event = Event::Lost; assert(s.poll(12) == Status::Unavailable); break;
        case 5: f.next.event = Event::Crashed; assert(s.poll(12) == Status::Crashed); break;
        case 6: s.disconnect(); s.disconnect(); break;
        case 7: assert(sub.status == Status::Unavailable && !sub.ticket.epoch); break;
        }
        assert(!s.pending() && s.draining() && !s.drain() && f.stops == 1 && !s.result().data);
        assert(s.poll(31) == Status::Busy && s.cancel(sub.ticket, 32) == Status::Busy);
        f.page[3000] = 0x31; // late writer
        assert(f.start(33, 60).status == Status::Busy && f.page[3000] == 0x31);
        assert(s.attach(22, 33) == Status::Busy && f.sends == 1);
        f.quiet = true;
        assert(s.drain() && !s.drain() && !s.draining());
        if (which >= 3) {
            assert(s.poll(33) == Status::Unavailable);
            assert(s.attach(21, 33) == Status::Stale);
            assert(s.attach(22, 33) == Status::Ready);
        }
        f.accepted = true;
        assert(f.start(34, 60).status == Status::Pending && f.live.context != old.context);
        f.next = {Event::Reply, old, {f.packet,12}};
        assert(s.poll(35) == Status::Stale);
        f.reply();
        assert(s.poll(36) == Status::Verified);
        s.disconnect();
        assert(!s.result().data && !s.draining() && f.stops == 1);
    }
}
// A short envelope must not retire the operation. A canonical matching
// completion with unknown or partial payload lengths must retire it as invalid,
// even if untouched zero bytes happen to be numerically correct.
void shortReturns() {
    Fixture f;
    std::memset(f.a, 0, sizeof(f.a));
    f.ready();
    f.frame();
    for (size_t n = 0; n < 12; ++n) {
        f.next.reply.size = n;
        assert(f.s.poll(12) == Status::InvalidReply && f.s.pending() && !f.s.result().data);
    }
    f.next.reply.size = 12;
    struct Counts { size_t descriptor, sums; };
    constexpr Counts cases[] = {{15,0}, {15,tile}, {16,0}, {16,tile-1},
                                {0,0}, {17,tile}, {16,tile+1}, {16,SIZE_MAX}};
    for (auto c : cases) {
        if (!f.s.pending()) {
            assert(f.start(13).status == Status::Pending);
            f.frame();
        }
        // Physical writes never exceed the buffer, even for bogus overreports.
        const auto d = c.descriptor <= sizeof(scalar) ? c.descriptor : sizeof(scalar);
        const auto n = c.sums <= tile ? c.sums : tile;
        std::memcpy(f.arg(2), scalar.bytes, d);
        std::memset(f.arg(3), 0, n);
        f.next.descriptorBytes = c.descriptor;
        f.next.sumsBytes = c.sums;
        assert(f.s.poll(13) == Status::InvalidReply && !f.s.pending() && !f.s.draining());
        assert(!f.s.result().data && !f.s.result().size && !f.stops);
    }
    assert(f.start(14).status == Status::Pending);
    f.reply();
    assert(f.s.poll(15) == Status::Verified && f.s.result().size == tile);
    std::puts("PASS short envelopes, partial/unknown/excess output lengths, zero-valued tail");
}

void lateOrReconnected(bool reconnect) {
    Fixture f;
    const auto first = f.ready();
    if (reconnect) {
        assert(f.s.cancel(first, 12) == Status::Cancelled);
        f.s.disconnect(); // do not reset a cancelled slot on loss
        assert(f.s.attach(22, 13) == Status::Busy);
    } else {
        assert(f.s.poll(29) == Status::Pending);
        assert(f.s.poll(30) == Status::TimedOut);
    }
    const auto receives = f.receives;
    f.reply(); // writer finishes AFTER cancellation or deadline
    uint8_t wire[12];
    std::memcpy(wire, f.packet, sizeof(wire));
    auto late = f.next;
    late.reply = {wire,sizeof(wire)};
    assert(f.s.poll(31) == Status::Busy && f.receives == receives);
    assert(f.s.draining() && !f.s.drain() && !f.s.result().data && f.stops == 1);
    f.quiet = true;
    assert(f.s.drain());
    if (reconnect) {
        assert(f.s.attach(21, 32) == Status::Stale);
        f.proof.ownedModule = false;
        assert(f.s.attach(22, 32) == Status::Unsupported && f.sends == 1);
        f.proof.ownedModule = true;
        assert(f.s.attach(22, 32) == Status::Ready);
    }
    const auto current = f.start(33, 60);
    assert(current.status == Status::Pending && f.live.context != late.call.context);
    assert(current.ticket.epoch == (reconnect ? 22u : 21u));
    assert(current.ticket.sequence == (reconnect ? first.sequence : first.sequence + 1));
    assert(f.s.cancel(first, 34) == Status::Stale);
    f.reply();
    const auto valid = f.next;
    f.next = late;
    assert(f.s.poll(35) == Status::Stale && f.s.pending());
    f.next = valid;
    f.next.call.ticket = first; // only epoch differs after reconnect
    assert(f.s.poll(36) == Status::Stale && !f.s.result().data);
    f.next.event = Event::Crashed;
    assert(f.s.poll(37) == Status::Stale && f.stops == 1);
    f.next = valid;
    f.next.reply = late.reply; // current routing key, old wire context
    assert(f.s.poll(38) == Status::Stale && f.s.pending());
    f.next = valid;
    assert(f.s.poll(39) == Status::Verified && !f.s.pending() && f.stops == 1);
    std::puts(reconnect ? "PASS cancel, drain, fresh proof, epoch replay with reused sequence"
                        : "PASS timeout, late writer, drain, stale receipt and stale wire context");
}

void hvxMismatch() {
    Fixture f;
    const checked_dot::Evidence valid{449,true,true,68,68,128,true,{hvx.bytes,sizeof(hvx)}};
    auto &c = f.proof.caps;
    c = valid;
    c.hvxArch = 69;
    assert(f.s.attach(21, 10) == Status::Unsupported);
    c = valid;
    c.hvxBytes = 64;
    assert(f.s.attach(21, 10) == Status::Unsupported);
    c = valid;
    c.signedVrmpy = false;
    assert(f.s.attach(21, 10) == Status::Unsupported && !f.sends);
    c = valid;
    f.ready();
    f.reply();
    std::memcpy(f.arg(2), scalar.bytes, sizeof(scalar));
    assert(f.s.poll(12) == Status::InvalidReply && !f.s.pending() && !f.s.result().data);
    f.s.disconnect();
    c.descriptor = {scalar.bytes,sizeof(scalar)};
    assert(f.s.attach(22, 13) == Status::Ready);
    assert(f.start(14).status == Status::Pending);
    f.reply();
    std::memcpy(f.arg(2), hvx.bytes, sizeof(hvx));
    assert(f.s.poll(15) == Status::InvalidReply && !f.s.pending() && !f.s.result().data);
    std::puts("PASS HVX arch, width, signed VRMPY and both descriptor substitutions");
}

// Known-answer path never calls Fixture::reply or any CPU dot implementation.
// Four (-128)*(-128) terms give 65536, encoded as 00 00 01 00 per lane.
void knownAnswer() {
    Fixture f;
    std::memset(f.a, 0x80, tile);
    std::memset(f.b, 0x80, tile);
    uint8_t expected[tile]{};
    for (size_t i = 2; i < tile; i += 4) expected[i] = 1;
    f.ready();
    const auto supply = [&] {
        f.frame();
        std::memcpy(f.arg(2), scalar.bytes, sizeof(scalar));
        std::memcpy(f.arg(3), expected, tile);
        f.next.descriptorBytes = sizeof(scalar);
        f.next.sumsBytes = tile;
    };
    assert(f.s.poll(12) == Status::Pending && !f.s.result().data);
    supply();
    f.arg(3)[tile - 2] ^= 1;
    assert(f.s.poll(13) == Status::Mismatch && !f.s.pending() && !f.s.result().data);
    assert(f.start(14).status == Status::Pending);
    supply();
    std::memset(f.a, 0, tile);
    std::memset(f.b, 0, tile);
    assert(f.s.poll(15) == Status::Verified);
    const auto out = f.s.result();
    assert(out.size == tile && out.data != f.arg(3));
    std::memset(f.arg(3), 0x55, tile);
    assert(std::memcmp(out.data, expected, tile) == 0);
    assert(f.start(16).status == Status::Pending && !f.s.result().data);
    supply(); // replay previous numerical answer for different, now zero inputs
    assert(f.s.poll(17) == Status::Mismatch && !f.s.result().data);
    std::puts("PASS fixed answer without peer arithmetic, wrong lane and previous answer rejected");
}
} // namespace

int main() {
    evidence();
    successAndReplay(false);
    successAndReplay(true);
    terminalErrors();
    drainPaths();
    shortReturns();
    lateOrReconnected(false);
    lateOrReconnected(true);
    hvxMismatch();
    knownAnswer();
    std::puts("dot_session: PASS (host fixtures only)");
}
