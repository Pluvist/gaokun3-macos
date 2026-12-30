// SPDX-License-Identifier: BSD-2-Clause-Patent
// Synthetic SMQ datagrams only. No driver, endpoint discovery or DSP execution.
#include "SmqChannel.h"
#ifdef HCDSP_REFERENCE
#include "X1ECdspCore.h"
#include "X1EFastRpcCore.h"
#endif
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>

#define CHECK(x) do { if (!(x)) { std::fprintf(stderr, "line %d: %s\n", __LINE__, #x); std::abort(); } } while (0)

namespace {
using namespace dot_session;
constexpr gkcdsp::Application app{69, 0x456, 7};
constexpr auto desc = dnk::describe(false);
constexpr uint64_t token = 0x123456789000ULL; // synthetic mapping, never dereferenced
constexpr uint8_t firstTx[] = {
    69,0,0,0, 42,0,0,0, 1,7,1,0,0,0,0,0,
    0x56,4,0,0, 0,2,2,3, 0,0x90,0x78,0x56,0x34,0x12,0,0, 0,16,0,0,0,0,0,0
};
constexpr uint8_t firstRx[] = {1,7,1,0,0,0,0,0, 0,0,0,0};

uint64_t le(const uint8_t *p) {
    uint64_t n = 0;
    for (int i = 7; i >= 0; --i) n = 256 * n + p[i];
    return n;
}

// This fixture only implements the datagram boundary. It never constructs a
// Receipt, relocates a request or supplies a calculated dot product.
struct Replay final : SmqPort {
    Binding binding{"nsp0", "cdsp", "fastrpcglink-apps-dsp", 5, app, 11,
        {true, true, Profile::PackedDot4V1, {3,2,2,{128,128,16,128}},
         {449,true,true,68,0,0,false,{desc.bytes,sizeof(desc)}}}};
    gkcdsp::Mapping map{token,4096};
    Coverage coverage{};
    Read next{};
    uint8_t tx[40]{}, rx[24]{};
    bool confirmed = true, sent = true, synced = true, idle = false;
    unsigned pins = 0, writes = 0, reads = 0, retires = 0, stops = 0, quietChecks = 0;
    Call owner{};
    gkcdsp::Buffer image{};
    bool deliverOnRetire = false;
    uint8_t sample[128]{};
    bool confirm(gkcdsp::Application, uint64_t, Binding &out) noexcept override {
        out = binding;
        return confirmed;
    }
    gkcdsp::Mapping pin(Call call, gkcdsp::Buffer control) noexcept override {
        CHECK(!owner.context);
        owner = call;
        image = control;
        coverage = {};
        ++pins;
        return map;
    }
    bool write(gkcdsp::Bytes data) noexcept override {
        CHECK(data.size == sizeof(tx));
        std::memcpy(tx, data.data, sizeof(tx));
        ++writes;
        return sent;
    }
    Read read(gkcdsp::Buffer b) noexcept override {
        ++reads;
        const auto r = next;
        next = {};
        if (r.state == ReadState::Datagram) {
            CHECK(r.copied <= b.size && r.copied <= sizeof(rx));
            std::memcpy(b.data, rx, r.copied);
        }
        return r;
    }
    void check(Call c) const {
        CHECK(owner.context && c.context == owner.context && c.ticket.epoch == owner.ticket.epoch &&
              c.ticket.sequence == owner.ticket.sequence);
    }
    bool retire(Call c, Coverage &w) noexcept override {
        check(c);
        ++retires;
        if (!synced) return false;
        if (deliverOnRetire) {
            // Model a noncoherent owner making a recorded output visible
            // at completion only. Do not read the verifier's expected values.
            CHECK(image.size == 4096 && le(image.data + 48) == token + 1024);
            std::memcpy(image.data + 896, desc.bytes, sizeof(desc));
            std::memcpy(image.data + 1024, sample, sizeof(sample));
            coverage = {sizeof(desc), sizeof(sample)};
        }
        w = coverage;
        owner = {};
        return true;
    }
    void cancel(Call c) noexcept override { check(c); ++stops; }
    bool quiet(Call c) noexcept override {
        check(c);
        ++quietChecks;
        if (idle) owner = {};
        return idle;
    }
    void packet(size_t bytes = 12) {
        std::memset(rx, 0, sizeof(rx));
        std::memcpy(rx, tx + 8, 8);
        next = {ReadState::Datagram, owner, bytes, bytes < 16 ? bytes : 16};
    }
};

struct Run {
    Replay port;
    SmqChannel wire{&port};
    DotSession session{wire, app, 10};
    uint8_t a[4096]{}, b[4096]{}, page[16384]{};
    size_t n = 128;
    void configure(size_t length) {
        n = length;
        port.binding.proof.method.lengths[0] = port.binding.proof.method.lengths[1] =
            port.binding.proof.method.lengths[3] = n;
        port.map.bytes = ((768 + 3*n + 4095) / 4096) * 4096;
    }
    void attach(size_t length = 128) {
        configure(length);
        CHECK(session.attach(11, 1) == Status::Ready);
        std::memset(a, 2, n);
        std::memset(b, 3, n);
    }
    Submission start(uint64_t now = 2, uint64_t deadline = 50) {
        return session.begin(42, {a,n}, {b,n}, {page,sizeof(page)}, now, deadline);
    }
    void outputs() {
        // Hard-coded reply image for [2,2,2,2] and [3,3,3,3].
        std::memcpy(page + 640 + 2*n, desc.bytes, 16);
        for (size_t i = 0; i < n; i += 4) page[768 + 2*n + i] = 24;
        port.coverage = {16,n};
    }
};

void replay() {
    Run f;
    f.attach();
    CHECK(f.start().status == Status::Pending);
    CHECK(std::memcmp(firstTx, f.port.tx, sizeof(firstTx)) == 0);
    CHECK(le(f.page) == token + 640 && le(f.page + 16) == token + 768);
    CHECK(le(f.page + 32) == token + 896 && le(f.page + 48) == token + 1024);
    for (size_t i = 0; i < 4; ++i) CHECK(le(f.page + 96 + 16*i) == token);
    CHECK(f.page[640] == 2 && f.page[768] == 3);
    CHECK(f.session.poll(3) == Status::Pending);
    constexpr size_t bad[] = {0, 8, 11, 13, 15, 17, 24};
    for (auto len : bad) {
        f.port.packet(len);
        CHECK(f.session.poll(4) == Status::InvalidReply);
        CHECK(f.session.pending() && f.port.retires == 0);
    }
    f.port.packet(16);
    f.port.rx[12] = 1;
    CHECK(f.session.poll(4) == Status::InvalidReply);
    f.port.packet();
    f.port.rx[7] ^= 1;
    CHECK(f.session.poll(5) == Status::Stale && f.port.retires == 0);
    CHECK(le(f.page) == token + 640 && !f.session.result().data);
    f.outputs();
    std::memcpy(f.port.rx, firstRx, sizeof(firstRx));
    const Read first{ReadState::Datagram, f.port.owner, sizeof(firstRx), sizeof(firstRx)};
    f.port.next = first;
    CHECK(f.session.poll(6) == Status::Verified && f.port.retires == 1);
    CHECK(le(f.page) == 640 && le(f.page + 96) == 0);
    CHECK(f.session.result().size == 128 && f.session.result().data[124] == 24);
    CHECK(f.start(7).status == Status::Pending);
    f.port.next = first; // duplicate of first
    CHECK(f.session.poll(8) == Status::Stale && f.port.retires == 1);
    f.port.packet(16);
    f.port.rx[8] = 0xff;
    CHECK(f.session.poll(9) == Status::Failed && !f.session.pending());
    CHECK(f.port.retires == 2 && !f.session.result().data);
}

void gates() {
    SmqChannel missing;
    DotSession offline(missing, app, 10);
    CHECK(offline.attach(11, 1) == Status::Unavailable);
    Run f;
    auto &b = f.port.binding;
    const auto good = b;
    auto denied = [&]() {
        CHECK(f.session.attach(11, 1) == Status::Unavailable);
        CHECK(!f.port.pins && !f.port.writes);
        b = good;
    };
    f.port.confirmed = false; denied(); f.port.confirmed = true;
    b.edge = "lpass"; denied();
    b.domain = "adsp"; denied();
    b.channel = "fastrpcglink-apps-dsp-extra"; denied();
    b.channel = nullptr; denied();
    b.remotePid = 0; denied();
    ++b.app.module; denied();
    ++b.epoch; denied();
    b.proof.ownedModule = false; denied();
    b.proof.ordinarySession = false; denied();
    constexpr gkcdsp::Mapping bad[] = {{0,4096},{token+1,4096},{token,4095},
                                      {UINT64_MAX - 4095,16384}};
    for (auto m : bad) {
        Run g;
        g.attach(m.bytes == 16384 ? 4096 : 128);
        g.port.map = m;
        CHECK(g.start().status == Status::Unavailable);
        CHECK(!g.port.writes && g.port.stops == 1 && g.session.draining());
        CHECK(le(g.page) == 640 && !g.session.drain());
        g.port.idle = true;
        CHECK(g.session.drain());
    }
}

void multiPage() {
    Run f;
    f.attach(4096);
    CHECK(f.start().status == Status::Pending);
    CHECK(le(f.port.tx + 32) == 16384);
    constexpr size_t offsets[] = {640,4736,8832,8960};
    constexpr size_t pages[] = {0,4096,8192,8192};
    constexpr size_t spans[] = {8192,8192,4096,8192};
    for (size_t i = 0; i < 4; ++i) {
        CHECK(le(f.page + 16*i) == token + offsets[i]);
        CHECK(le(f.page + 96 + 16*i) == token + pages[i]);
        CHECK(le(f.page + 104 + 16*i) == spans[i]);
    }
    f.outputs();
    f.port.packet(16);
    CHECK(f.session.poll(3) == Status::Verified);
    CHECK(f.session.result().size == 4096 && f.session.result().data[4092] == 24);
    for (size_t i = 0; i < 4; ++i) CHECK(le(f.page + 96 + 16*i) == pages[i]);
}

void badReturns() {
    for (int i = 0; i < 7; ++i) {
        Run f;
        f.attach();
        CHECK(f.start().status == Status::Pending);
        f.outputs();
        f.port.packet();
        switch (i) {
        case 0: f.port.coverage = {}; break;
        case 1: --f.port.coverage.sumsBytes; break;
        case 2: ++f.port.coverage.descriptorBytes; break;
        case 3: f.page[96] ^= 1; break;
        case 4: f.page[8] ^= 1; break;
        case 5: f.page[1024] ^= 1; break;
        case 6: // Undetectable to the zero-based codec alone.
            for (size_t j = 0; j < 4; ++j) {
                std::memset(f.page + 16*j + 2, 0, 6);
                f.page[16*j + 1] &= 0x0f;
                std::memset(f.page + 96 + 16*j, 0, 8);
            }
        }
        CHECK(f.session.poll(4) == (i == 5 ? Status::Mismatch : Status::InvalidReply));
        CHECK(!f.session.pending() && !f.session.result().data && f.port.retires == 1);
    }
}

void lifecycle() {
    for (int i = 0; i < 6; ++i) {
        Run f;
        f.attach();
        f.port.sent = i != 0;
        auto sub = f.start();
        CHECK(sub.status == (i == 0 ? Status::Unavailable : Status::Pending));
        switch (i) {
        case 0: break;
        case 1: CHECK(f.session.cancel(sub.ticket, 4) == Status::Cancelled); break;
        case 2: f.port.packet(); CHECK(f.session.poll(50) == Status::TimedOut && !f.port.reads); break;
        case 3: f.port.next = {ReadState::Closed,f.port.owner,0,0}; CHECK(f.session.poll(4) == Status::Unavailable); break;
        case 4: f.port.next = {ReadState::Crashed,f.port.owner,0,0}; CHECK(f.session.poll(4) == Status::Crashed); break;
        case 5: f.port.packet(); f.port.synced = false; CHECK(f.session.poll(4) == Status::Unavailable); break;
        }
        CHECK(f.port.stops == 1 && f.session.draining() && !f.session.drain());
        CHECK(f.start(51).status == Status::Busy && f.port.writes == 1);
        if (i == 1) f.port.packet(); // queued echo from the cancelled registration
        f.page[0] = 0x77; // late writer before quiet
        f.port.idle = true;
        CHECK(f.session.drain() && f.page[0] == 0x77 && !f.session.result().data);
        if (i == 1) {
            CHECK(f.start(5).status == Status::Pending);
            CHECK(f.session.poll(6) == Status::Stale && !f.port.retires);
            CHECK(f.session.pending() && !f.session.result().data);
            f.outputs();
            f.port.packet();
            CHECK(f.session.poll(7) == Status::Verified);
        }
    }
}
void shutdownAndReuse() {
    Run f;
    f.attach(4096);
    const auto sub = f.start();
    CHECK(sub.status == Status::Pending);
    f.port.packet(); // old completion remains queued across shutdown
    f.session.disconnect();
    f.page[16383] = 0x77; // simulated late write before quiet
    for (unsigned i = 0; i < 64; ++i) {
        f.session.disconnect();
        CHECK(f.session.draining() && !f.session.pending());
        CHECK(f.session.poll(3) == Status::Busy && f.start(3).status == Status::Busy);
        CHECK(f.session.cancel(sub.ticket, 3) == Status::Busy);
    }
    CHECK(f.port.stops == 1 && !f.port.quietChecks && !f.port.reads && !f.port.retires);
    CHECK(!f.session.drain() && f.port.quietChecks == 1 && f.port.owner.context);
    f.port.idle = true;
    CHECK(f.session.drain() && f.page[16383] == 0x77 && !f.port.owner.context);
    for (unsigned i = 0; i < 64; ++i) {
        f.session.disconnect();
        CHECK(!f.session.drain() && f.session.poll(4) == Status::Unavailable);
        CHECK(f.start(4).status == Status::Unavailable);
    }
    CHECK(f.port.stops == 1 && f.port.quietChecks == 2 && f.port.pins == 1 && !f.port.reads);
    f.port.binding.epoch = 12;
    CHECK(f.session.attach(12, 5) == Status::Ready);
    CHECK(f.start(6).status == Status::Pending && f.page[16383] == 0);
    CHECK(f.session.poll(7) == Status::Stale && !f.port.retires);
    f.outputs();
    f.port.packet();
    CHECK(f.session.poll(8) == Status::Verified && f.port.retires == 1);
    CHECK(f.port.pins == 2 && f.port.writes == 2 && f.port.reads == 2);
}

void deadlineThenShrink() {
    Run f;
    f.attach(4096);
    CHECK(f.start().status == Status::Pending);
    f.port.packet();
    // A new submission at the live deadline must expire only the old call.
    CHECK(f.start(50, UINT64_MAX).status == Status::TimedOut);
    CHECK(f.session.draining() && f.port.stops == 1 && !f.port.reads && f.port.pins == 1);
    f.session.disconnect(); // must detach even though cancellation is in progress
    CHECK(!f.session.drain() && f.port.owner.context);
    std::memset(f.page, 0xa5, sizeof(f.page)); // last write by the old owner
    f.port.idle = true;
    CHECK(f.session.drain() && f.port.quietChecks == 2 && f.port.stops == 1);

    // Reuse the same allocation for a one-row invocation in a fresh epoch.
    f.port.binding.epoch = 12;
    f.configure(128);
    CHECK(f.session.attach(12, 51) == Status::Ready);
    CHECK(f.start(52, UINT64_MAX).status == Status::Pending && f.port.image.size == 4096);
    for (size_t i = 160; i < 640; ++i) CHECK(f.page[i] == 0);
    CHECK(!std::memcmp(f.page + 640, f.a, 128) && !std::memcmp(f.page + 768, f.b, 128));
    for (size_t i = 896; i < 4096; ++i) CHECK(f.page[i] == 0);
    for (size_t i = 4096; i < sizeof(f.page); ++i) CHECK(f.page[i] == 0xa5);
    CHECK(f.session.poll(53) == Status::Stale && !f.port.retires && f.session.pending());
    f.outputs();
    f.port.packet(16);
    CHECK(f.session.poll(UINT64_MAX - 1) == Status::Verified && f.port.retires == 1);
    CHECK(f.session.result().size == 128 && f.port.pins == 2 && f.port.writes == 2);
}

// Run last. Advance the host allocator so the next registration reuses the
// low context word and the local ticket sequence, but neither full identity.
void lateReplyAfterRestart() {
    Run f;
    f.attach();
    CHECK(f.start().status == Status::Pending);
    const auto old = f.port.owner;
    f.port.packet(16);
    uint8_t late[16];
    std::memcpy(late, f.port.rx, sizeof(late));
    f.session.disconnect();
    CHECK(!f.session.drain() && f.start(3).status == Status::Busy && !f.port.reads);
    f.port.idle = true;
    CHECK(f.session.drain() && f.port.stops == 1 && !f.port.retires);

    const auto next = (old.context >> 16) + 65536;
    CHECK(gkcdsp::detail::sequences.resume(next, next));
    f.port.binding.epoch = 12;
    CHECK(f.session.attach(12, 4) == Status::Ready);
    CHECK(f.start(5).status == Status::Pending);
    const auto live = f.port.owner;
    CHECK(live.context - old.context == (uint64_t(1) << 32));
    CHECK(live.ticket.sequence == old.ticket.sequence && live.ticket.epoch != old.ticket.epoch);
    CHECK(f.session.poll(6) == Status::Stale && !f.port.retires); // old registration

    // The same wire bytes now arrive on the current registration. Even a
    // complete, numerically correct output must not allow early retirement.
    f.outputs();
    f.port.packet(16);
    std::memcpy(f.port.rx, late, sizeof(late));
    CHECK(f.session.poll(7) == Status::Stale && f.session.pending());
    CHECK(!f.port.retires && f.port.owner.context == live.context);
    CHECK(le(f.page) == token + 640 && !f.session.result().data);
    CHECK(f.session.cancel(old.ticket, 8) == Status::Stale && f.port.stops == 1);
    f.port.packet();
    CHECK(f.session.poll(9) == Status::Verified && f.port.retires == 1);
    CHECK(f.session.result().size == 128 && f.session.result().data[124] == 24);
    f.session.disconnect();
    CHECK(!f.session.result().data && !f.session.draining() && f.port.stops == 1);
    std::puts("hcdsp: PASS (restart, stale registration and low-word wire collision)");
}

void notifications() {
    Run f;
    f.attach();
    f.port.deliverOnRetire = true;
    for (size_t i = 0; i < 128; i += 4) f.port.sample[i] = 24;
    CHECK(f.start().status == Status::Pending);
    const auto old = f.port.owner;
    f.session.disconnect();
    CHECK(f.session.draining());
    f.port.idle = true;
    CHECK(f.session.drain());
    f.port.binding.epoch = 12;
    CHECK(f.session.attach(12, 3) == Status::Ready);
    CHECK(f.start(4).status == Status::Pending);
    const auto now = f.port.owner;
    CHECK(old.ticket.epoch != now.ticket.epoch && old.ticket.sequence == now.ticket.sequence);
    CHECK(f.session.poll(5) == Status::Pending && !f.session.result().data);

    // Every wire context below is correct. Only the saved notification
    // identity is wrong. Never relabel queued events with the current ticket.
    for (int i = 0; i < 5; ++i) {
        f.port.packet();
        auto &event = f.port.next;
        switch (i) {
        case 0: event.source.ticket = old.ticket; break;
        case 1: ++event.source.ticket.sequence; break;
        case 2: event.source.context = old.context; break;
        case 3: event.source = {}; break;
        case 4: event = {ReadState::Closed,old,0,0}; break;
        }
        CHECK(f.session.poll(6) == Status::Stale && !f.port.retires);
        CHECK(f.session.pending() && !f.session.result().data && f.page[1024] == 0);
    }
    // Exercise every truncation including 16 -> 12 and 12 -> 8. Trailing
    // bytes left by an earlier notification must not complete the call.
    for (size_t original : {12u,16u}) {
        for (size_t copied = 0; copied < original; ++copied) {
            f.port.packet(original);
            f.port.next.copied = copied;
            CHECK(f.session.poll(7) == Status::InvalidReply && f.session.pending());
            CHECK(!f.port.retires && f.page[1024] == 0);
        }
    }
    f.port.packet();
    f.port.rx[2] ^= 1;
    CHECK(f.session.poll(8) == Status::Stale && !f.port.retires);
    f.port.packet();
    CHECK(f.session.poll(9) == Status::Verified && f.port.retires == 1);
    CHECK(f.session.result().size == sizeof(f.port.sample));
    CHECK(std::memcmp(f.session.result().data, f.port.sample, sizeof(f.port.sample)) == 0);

    // Only the recorded backend payload changes. Identical inputs and
    // completion status must not make a corrupt lane pass verification.
    f.port.sample[124] ^= 1;
    CHECK(f.start(10).status == Status::Pending);
    f.port.packet();
    CHECK(f.session.poll(11) == Status::Mismatch && !f.session.result().data);
    CHECK(f.port.retires == 2 && f.page[1024+124] == 25);
    std::puts("hcdsp: PASS (notification epochs, 28 truncations, delayed writes and changed lane)");
}

void rejectBeforePublish() {
    gkcdsp::FastRpc rpc(app);
    gkcdsp::SmqInvoke frame;
    gkcdsp::Method m{3,2,2,{128,128,16,128}};
    uint8_t page[4096]{}, source[128]{}, before[4096]{};
    gkcdsp::Bytes in[] = {{source,128},{source,128}};
    CHECK(rpc.begin(42, m, in, 2, {page,sizeof(page)}) == gkcdsp::Status::Ok);
    auto publish = [&] {
        return frame.publish(app, m, rpc.pendingId(), rpc.message(),
                             {page,sizeof(page)}, {token,sizeof(page)});
    };
    constexpr size_t fields[] = {0,8,64,68,96,104,159,160,639};
    for (auto pos : fields) {
        page[pos] ^= 1;
        std::memcpy(before, page, sizeof(page));
        CHECK(!publish().data && std::memcmp(before, page, sizeof(page)) == 0);
        page[pos] ^= 1;
    }
    ++m.number;
    CHECK(!publish().data);
    --m.number;
    std::memcpy(before, page, sizeof(page));
    CHECK(publish().size == 40 && !publish().data && le(rpc.message().data + 24) == 0);
    CHECK(frame.reclaim() && std::memcmp(before, page, sizeof(page)) == 0 && !frame.reclaim());
}

#ifdef HCDSP_REFERENCE
void differential() {
    static_assert(sizeof(X1ECdspMsg) == 40 && sizeof(X1EFrpcMsg) == 40);
    static_assert(offsetof(X1ECdspMsg, ctx) == 8 && offsetof(X1EFrpcMsg, addr) == 24);
    static_assert(offsetof(X1ECdspRsp, retval) == 8 && offsetof(X1EFrpcRsp, pad) == 12);
    for (size_t rows = 1; rows <= 32; ++rows) {
        Run f;
        const auto n = rows * 128;
        const auto method = uint32_t(rows - 1);
        f.port.binding.proof.method.number = method;
        f.attach(n);
        // Distinct byte patterns expose swapped inputs and short copies.
        for (size_t j = 0; j < n; j += 4) {
            f.a[j] = uint8_t(1 + j % 3);
            f.b[j] = uint8_t(24 / f.a[j]);
            f.a[j+1] = uint8_t(j / 4);
            f.b[j+1] = f.a[j+2] = f.a[j+3] = 0;
            f.b[j+2] = uint8_t(255 - j / 4);
        }
        CHECK(f.start().status == Status::Pending);
        X1ECdspPackArg args[4]{};
        args[0].ptr = f.a;
        args[1].ptr = f.b;
        args[0].len = args[1].len = args[3].len = n;
        args[2].len = 16;
        uint8_t expected[16384]{};
        X1ECdspPackLayout layout{};
        X1ECdspMsg msg{};
        const auto sc = x1e_cdsp_scalars(0,method,2,2,0,0);
        CHECK(sc == x1e_frpc_scalars(method,2,2));
        CHECK(x1e_cdsp_pack_invoke(expected, token, sizeof(expected), app.client, 42,
              f.port.owner.context, app.module, sc, args, &layout, &msg) == 0);
        CHECK(layout.aligned_size == f.port.map.bytes);
        CHECK(std::memcmp(&msg, f.port.tx, sizeof(msg)) == 0);
        CHECK(std::memcmp(expected, f.page, layout.aligned_size) == 0);
        X1EFrpcArg otherArgs[4]{};
        for (size_t i = 0; i < 4; ++i)
            otherArgs[i] = {args[i].ptr, uint32_t(args[i].len)};
        X1EFrpcLayout otherLayout{};
        X1EFrpcMsg otherMsg{};
        std::memset(expected, 0xff, sizeof(expected));
        CHECK(x1e_frpc_pack_invoke(expected, token, sizeof(expected), app.client, 42,
              f.port.owner.context, app.module, sc, otherArgs, &otherLayout, &otherMsg) == 0);
        CHECK(otherLayout.aligned_size == f.port.map.bytes);
        CHECK(std::memcmp(&otherMsg, f.port.tx, sizeof(otherMsg)) == 0);
        CHECK(std::memcmp(expected, f.page, otherLayout.aligned_size) == 0);
        f.outputs();
        f.port.packet(rows % 2 ? 12 : 16);
        X1ECdspRsp rsp{};
        CHECK(x1e_cdsp_parse_rsp(f.port.rx, uint32_t(f.port.next.bytes), &rsp) == 0);
        CHECK(rsp.ctx == f.port.owner.context && !rsp.retval && !rsp.pad);
        X1EFrpcRsp otherRsp{};
        CHECK(x1e_frpc_parse_rsp(f.port.rx, uint32_t(f.port.next.bytes), &otherRsp) == 0);
        CHECK(rsp.ctx == otherRsp.ctx && rsp.retval == otherRsp.retval && rsp.pad == otherRsp.pad);
        CHECK(f.session.poll(3) == Status::Verified);
    }
    std::puts("hcdsp: PASS (32 relocated images, messages and replies vs both pinned C cores)");
}
#endif
} // namespace

int main() {
    replay();
    notifications();
    rejectBeforePublish();
#ifdef HCDSP_REFERENCE
    differential();
#endif
    gates();
    multiPage();
    badReturns();
    lifecycle();
    shutdownAndReuse();
    deadlineThenShrink();
    lateReplyAfterRestart();
    std::puts("hcdsp: PASS (synthetic wire replay, endpoint gates, relocation, ownership and drain)");
}
