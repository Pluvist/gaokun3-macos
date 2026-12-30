// SPDX-License-Identifier: BSD-2-Clause-Patent
// In-memory GLINK peers. Only the resource evidence and response bytes are
// fixtures. No device, DSP execution, boot sequence or transport stubs.
#include "QcomGlink.h"
// Count adapter attempts, including calls that emit no FIFO data. Always run
// the pinned C implementation with the original arguments and return code.
static unsigned sendAttempts;
static int trackedSend(QcomGlink *g, QcomGlinkChannel *c, const void *p, uint32_t n) {
    ++sendAttempts;
    return qcom_glink_send(g, c, p, n);
}
#define qcom_glink_send trackedSend
#include "GlinkSmqPort.h"
#undef qcom_glink_send
#include <cstdio>
#include <cstdlib>
#include <cstring>

#define CHECK(x) do { if (!(x)) { std::fprintf(stderr, "line %d: %s\n", __LINE__, #x); std::abort(); } } while (0)

namespace {
using namespace dot_session;
constexpr gkcdsp::Application app{69, 0x456, 7};
constexpr auto descriptor = dnk::describe(false);
constexpr uint64_t token = 4096; // synthetic relocation token, never dereferenced

struct Pipe {
    uint32_t head{}, tail{};
    uint8_t data[512]{};
    QcomGlinkFifo fifo() { return {&head, &tail, data, sizeof(data)}; }
    void command(uint16_t cmd, uint16_t cid, uint32_t value = 0) {
        const auto f = fifo();
        CHECK(qcom_glink_tx_avail(&f) >= 8);
        gkcdsp::detail::put(data+head, cmd, 2);
        gkcdsp::detail::put(data+head+2, cid, 2);
        gkcdsp::detail::put(data+head+4, value, 4);
        head = (head + 8) % sizeof(data);
    }
    void fill(uint16_t cid, unsigned leave = 0) {
        const auto f = fifo();
        while (qcom_glink_tx_avail(&f) > leave) command(QCOM_GLINK_SIGNALS, cid);
        CHECK(qcom_glink_tx_avail(&f) == leave);
    }
};

struct Run final : GlinkResources {
    Pipe tx, rx;
    QcomGlink host{}, peer{};
    QcomGlinkChannel *remote{};
    GlinkSmqPort port{host, *this};
    const uint64_t expectedEpoch;
    DotSession session;
    SequenceRange range{1,4096};
    Binding proof{"nsp0", "cdsp", "fastrpcglink-apps-dsp", 5, app, 11,
        {true,true,Profile::PackedDot4V1,{3,2,2,{128,128,16,128}},
         {449,true,true,68,0,0,false,{descriptor.bytes,sizeof(descriptor)}}}};
    uint8_t peerStorage[128]{}, page[4096]{}, a[128]{}, b[128]{};
    uint8_t response[32]{}, device[sizeof(page)]{};
    Call live{};
    Coverage coverage{16,128};
    bool valid = true, mapped = true, synced = true, fenced = true, quietNow = false;
    bool corrupt = false, deviceOwned = false, closeOnPublish = false;
    unsigned probes{}, pins{}, publishes{}, requests{}, retires{}, stops{}, unsent{}, returns{};

    explicit Run(uint64_t epoch = 11, unsigned intents = 2)
        : expectedEpoch(epoch), session(port.channel(), app, epoch - 1) {
        proof.epoch = epoch;
        qcom_glink_init(&host, tx.fifo(), rx.fifo(), nullptr, nullptr);
        qcom_glink_init(&peer, rx.fifo(), tx.fifo(), nullptr, nullptr);
        const QcomGlinkClient client{nullptr, onRequest};
        CHECK(intents && intents <= sizeof(peerStorage)/64);
        remote = qcom_glink_channel(&peer, "fastrpcglink-apps-dsp", 64, intents,
                                    peerStorage, &client, this, 1);
        CHECK(remote);
        std::memset(a, 2, sizeof(a));
        std::memset(b, 3, sizeof(b));
    }
    void pump() {
        for (unsigned n = 0; n < 12; ++n) {
            CHECK(qcom_glink_poll(&peer) >= 0);
            CHECK(qcom_glink_poll(&host) >= 0);
        }
    }
    void connect(bool deferred = false) {
        if (deferred) qcom_glink_channel_defer_rx(remote, 1);
        CHECK(port.registerChannel() && !port.registerChannel());
        CHECK(session.attach(expectedEpoch, 1) == Status::Unavailable);
        pump();
        CHECK(remote->up && host.version_agreed && peer.version_agreed);
        CHECK(session.attach(expectedEpoch, 1) == Status::Ready);
    }
    Submission start(uint64_t now = 2) {
        return session.begin(42, {a,sizeof(a)}, {b,sizeof(b)}, {page,sizeof(page)}, now, now+10);
    }
    void send(unsigned bytes = 12) {
        CHECK(bytes <= sizeof(response));
        CHECK(qcom_glink_send(&peer, remote, response, bytes) == QcomGlinkOk);
        pump();
    }

    static void onRequest(void *ctx, QcomGlinkChannel *c, const uint8_t *p, uint32_t n) {
        using gkcdsp::detail::get;
        auto &f = *static_cast<Run *>(ctx);
        CHECK(c == f.remote && n == 40 && f.publishes > f.requests && f.deviceOwned);
        CHECK(get(p,4) == 69 && get(p+4,4) == 42 && get(p+8,8) == f.live.context);
        CHECK(get(p+16,4) == app.module && get(p+20,4) == 0x03020200);
        CHECK(get(p+24,8) == token && get(p+32,8) == sizeof(f.page));
        CHECK(get(f.device,8) == token + 640 && f.device[640] == 2 && f.device[768] == 3);
        std::memcpy(f.response, p+8, 8);
        ++f.requests;
    }
    bool authorize(const QcomGlink &g, Binding &out, SequenceRange &reserved) noexcept override {
        out = proof;
        reserved = range;
        return &g == &host && valid;
    }
    bool current(const QcomGlink &g, uint64_t epoch) noexcept override {
        ++probes;
        return &g == &host && epoch == expectedEpoch && valid;
    }
    void check(Call c) {
        CHECK(live.context && c.context == live.context && c.ticket.epoch == live.ticket.epoch &&
              c.ticket.sequence == live.ticket.sequence);
    }
    gkcdsp::Mapping pin(Call c, gkcdsp::Buffer image) noexcept override {
        CHECK(!live.context && image.data == page && image.size == sizeof(page));
        CHECK(gkcdsp::detail::get(page,8) == 640);
        live = c;
        ++pins;
        return {mapped ? token : 0, sizeof(page)};
    }
    bool publish(Call c) noexcept override {
        check(c);
        CHECK(gkcdsp::detail::get(page,8) == token + 640 && page[640] == 2 && page[768] == 3);
        // Split views model a noncoherent mapping. Even a failed publish
        // can require unwind. Poison the CPU view until the owner returns it.
        CHECK(!deviceOwned);
        std::memcpy(device, page, sizeof(page));
        std::memset(page, 0xa5, sizeof(page));
        deviceOwned = true;
        ++publishes;
        if (closeOnPublish) rx.command(QCOM_GLINK_CLOSE, remote->lcid);
        return synced;
    }
    void syncCpu() {
        CHECK(deviceOwned);
        for (auto byte : page) CHECK(byte == 0xa5);
        std::memcpy(page, device, sizeof(page));
        deviceOwned = false;
        ++returns;
    }
    bool retire(Call c, Coverage &out) noexcept override {
        check(c);
        ++retires;
        if (!fenced) return false;
        // Make fixed, independently supplied fixture bytes visible only at
        // ownership transfer. The captured SMQ status contains no lengths.
        CHECK(gkcdsp::detail::get(device+48,8) == token + 1024);
        uint8_t sample[128]{};
        for (unsigned j = 0; j < sizeof(sample); j += 4) sample[j] = 24;
        if (corrupt) sample[124] ^= 1;
        CHECK(coverage.descriptorBytes <= sizeof(descriptor) && coverage.sumsBytes <= sizeof(sample));
        std::memcpy(device+896, descriptor.bytes, coverage.descriptorBytes);
        std::memcpy(device+1024, sample, coverage.sumsBytes);
        syncCpu();
        out = coverage;
        live = {};
        return true;
    }
    void cancel(Call c) noexcept override { check(c); ++stops; }
    void cancelUnsent(Call c) noexcept override { cancel(c); ++unsent; }
    bool quiet(Call c) noexcept override {
        check(c);
        if (quietNow) {
            if (deviceOwned) syncCpu();
            live = {};
        }
        return quietNow;
    }
    void drain() {
        CHECK(session.draining() && !session.drain() && stops == 1);
        CHECK(start(13).status == Status::Busy);
        quietNow = true;
        CHECK(session.drain() && !session.result().data && !live.context && !deviceOwned);
        CHECK(!session.drain() && returns == publishes);
    }
};

void gates() {
    using gkcdsp::detail::kLastSequence;
    gkcdsp::detail::Sequence seq{9};
    CHECK(seq.resume(1,9) && seq.take() == 9 && !seq.resume(1,9));
    CHECK(seq.resume(kLastSequence,kLastSequence) && seq.take() == kLastSequence);
    CHECK(!seq.resume(1,kLastSequence) && !seq.take());
    for (unsigned i = 0; i < 15; ++i) {
        Run f;
        switch (i) {
        case 0: f.proof.edge = "lpass"; break;
        case 1: f.proof.domain = "adsp"; break;
        case 2: f.proof.remotePid = 2; break;
        case 3: f.proof.channel = "fastrpcglink-apps-dsp-extra"; break;
        case 4: f.proof.proof.ordinarySession = false; break;
        case 5: f.proof.proof.ownedModule = false; break;
        case 6: f.proof.proof.caps.local = false; break;
        case 7: f.proof.app.module = 0; break;
        case 8: f.proof.epoch = 10; break;
        case 9: f.valid = false; break;
        case 10: f.range = {}; break;
        case 11: f.range = {4,3}; break;
        case 12: f.range = {1,gkcdsp::detail::kLastSequence+1}; break;
        case 13: f.proof.proof.caps.applicationCdsp = false; break;
        case 14: // The audio edge can offer exactly the same service name.
            f.proof.edge = "lpass";
            f.proof.domain = "adsp";
            f.proof.remotePid = 2;
            break;
        }
        CHECK(!f.port.registerChannel() && !f.host.channel[0].used && !f.tx.head);
        CHECK(!f.pins && !f.publishes);
    }
    Run f;
    GlinkSmqPort wrong(f.peer, f), second(f.host, f);
    CHECK(!wrong.registerChannel());
    f.connect();
    CHECK(!second.registerChannel() && !f.host.channel[1].used);
}

void replay() {
    Run f;
    f.connect();
    for (unsigned i = 0; i < 32; ++i) {
        const auto now = 2 + 10*i;
        CHECK(f.start(now).status == Status::Pending);
        f.pump();
        CHECK(f.requests == i+1 && f.publishes == f.requests);
        CHECK(f.session.poll(now+1) == Status::Pending && !f.session.result().data);
        f.response[0] ^= 1;
        f.send();
        f.response[0] ^= 1;
        f.send(17); // canonical prefix, oversized datagram
        f.send(i%2 ? 12 : 16);
        f.send(); // duplicate, must not survive retirement
        CHECK(f.session.poll(now+2) == Status::Stale);
        CHECK(f.session.poll(now+3) == Status::InvalidReply && f.retires == i);
        CHECK(f.session.poll(now+4) == Status::Verified && f.retires == i+1);
        const auto r = f.session.result();
        CHECK(r.size == 128 && r.data[124] == 24 && gkcdsp::detail::get(f.page,8) == 640);
    }
    CHECK(!f.host.dropped && !f.peer.dropped);
    f.corrupt = true;
    CHECK(f.start(330).status == Status::Pending);
    f.pump();
    f.send();
    CHECK(f.session.poll(331) == Status::Mismatch && !f.session.result().data);
}

void backpressure() {
    for (unsigned i = 0; i < 4; ++i) {
        Run f;
        f.connect(true);
        const auto sub = f.start();
        CHECK(sub.status == Status::Pending);
        f.pump();
        CHECK(f.remote->rx_not_ready_refusals && !f.requests && f.publishes == 1);
        gkcdsp::detail::put(f.response, f.live.context, 8);
        f.send(); // matching context before TX, cannot satisfy this request
        CHECK(f.session.poll(3) == Status::Pending && !f.retires);
        f.pump();
        if (i == 1) CHECK(f.session.cancel(sub.ticket, 4) == Status::Cancelled);
        if (i == 2) f.valid = false;
        qcom_glink_channel_rx_ready(&f.peer, f.remote);
        f.pump();
        CHECK(!f.requests);
        if (!i) {
            CHECK(f.session.poll(4) == Status::Pending);
            f.pump();
            CHECK(f.requests == 1 && f.publishes == 1 && !f.retires);
            CHECK(f.session.poll(5) == Status::Pending);
            f.send();
            CHECK(f.requests == 1 && f.session.poll(6) == Status::Verified);
        } else {
            if (i == 2) CHECK(f.session.poll(4) == Status::Unavailable);
            if (i == 3) CHECK(f.session.poll(12) == Status::TimedOut);
            f.drain();
            f.pump();
            CHECK(!f.requests && f.publishes == 1 && !f.retires && f.unsent == 1);
        }
    }
}

// Split an actual peer TX frame in the host FIFO before the receiver polls.
// This keeps the peer's intent busy until the real RX_DONE_W_REUSE arrives.
unsigned fragmented(Run &f, unsigned n, unsigned cut, uint64_t now) {
    using namespace gkcdsp::detail;
    auto &pipe = f.rx;
    CHECK(pipe.head == pipe.tail && cut && cut < n && n <= sizeof(f.response));
    CHECK(qcom_glink_send(&f.peer, f.remote, f.response, n) == QcomGlinkOk);
    uint8_t frame[48]{};
    CHECK(pipe.head == (pipe.tail + roundUp(16+n,8)) % sizeof(pipe.data));
    for (unsigned i = 0; i < 16+n; ++i)
        frame[i] = pipe.data[(pipe.tail+i) % sizeof(pipe.data)];
    CHECK(get(frame,2) == QCOM_GLINK_TX_DATA && get(frame+8,4) == n && !get(frame+12,4));
    const auto iid = unsigned(get(frame+4,4));
    CHECK(iid && iid <= f.host.channel[0].intent_count);
    auto &intent = f.host.channel[0].local[iid-1];
    pipe.head = pipe.tail;
    auto part = [&](unsigned offset, unsigned size) {
        uint8_t packet[48]{};
        std::memcpy(packet, frame, 8);
        put(packet, offset ? QCOM_GLINK_TX_DATA_CONT : QCOM_GLINK_TX_DATA, 2);
        put(packet+8, size, 4);
        put(packet+12, n-offset-size, 4);
        std::memcpy(packet+16, frame+16+offset, size);
        for (unsigned i = 0; i < roundUp(16+size,8); ++i) {
            pipe.data[pipe.head] = packet[i];
            pipe.head = (pipe.head+1) % sizeof(pipe.data);
        }
        f.pump();
    };
    const auto before = f.host.rx_data;
    part(0,cut);
    CHECK(intent.fill == cut && f.host.rx_data == before);
    CHECK(f.session.poll(now) == Status::Pending && !f.retires);
    part(cut,n-cut);
    CHECK(f.host.rx_data == before+1 && !intent.fill && !intent.busy && intent.advertised);
    return iid;
}

// A complete datagram can wait in the FIFO, or the first part can already
// be in a local intent. Neither is a response to a request still awaiting TX.
void preSend() {
    unsigned premature = 0;
    for (unsigned split = 0; split < 2; ++split) {
        Run f;
        f.connect(true);
        CHECK(f.start().status == Status::Pending);
        f.pump();
        CHECK(!f.requests && f.remote->rx_not_ready_refusals);
        qcom_glink_channel_rx_ready(&f.peer, f.remote);
        f.pump();
        gkcdsp::detail::put(f.response, f.live.context, 8);
        if (split) {
            // poll(3) runs between the first fragment and its continuation.
            fragmented(f, 12, 8, 3);
        } else {
            CHECK(qcom_glink_send(&f.peer, f.remote, f.response, 12) == QcomGlinkOk);
            CHECK(f.session.poll(3) == Status::Pending);
            CHECK(qcom_glink_poll(&f.host) > 0);
        }
        const auto status = f.session.poll(4);
        if (status != Status::Pending || f.requests || f.retires || f.session.result().data) {
            std::fprintf(stderr, "pre-TX split=%u requests=%u retires=%u verified=%d\n",
                         split, f.requests, f.retires, status == Status::Verified);
            ++premature;
            continue;
        }
        f.pump();
        CHECK(f.requests == 1 && f.publishes == 1);
        f.send();
        CHECK(f.session.poll(5) == Status::Verified && f.retires == 1);
    }
    CHECK(!premature);
    std::puts("icdsp: PASS (pre-TX complete and partial replies discarded before retry)");
}

void segments() {
    Run f;
    f.connect();
    CHECK(f.host.features & QCOM_GLINK_FEATURE_INTENT_REUSE);
    CHECK(f.start().status == Status::Pending);
    f.pump();
    const auto iid = fragmented(f, 11, 8, 3);
    CHECK(f.session.poll(4) == Status::InvalidReply);
    CHECK(fragmented(f, 17, 12, 5) == iid); // first fragment alone looks canonical
    CHECK(f.session.poll(6) == Status::InvalidReply);
    f.response[2] ^= 1;
    CHECK(fragmented(f, 12, 5, 7) == iid);
    CHECK(f.session.poll(8) == Status::Stale);
    f.response[2] ^= 1;
    CHECK(fragmented(f, 16, 12, 9) == iid);
    CHECK(f.session.poll(10) == Status::Verified && f.retires == 1);
    CHECK(!f.host.dropped && !f.peer.dropped);
    // Descriptor byte 15 and the last sum byte are both zero. Their absence
    // is invisible to equality checks on initially zeroed storage.
    for (unsigned i = 0; i < 2; ++i) {
        f.coverage = i ? Coverage{15,128} : Coverage{16,127};
        CHECK(f.start(11+2*i).status == Status::Pending);
        f.pump();
        f.send();
        CHECK(f.session.poll(12+2*i) == Status::InvalidReply && !f.session.result().data);
        CHECK(f.page[896+15] == 0 && f.page[1024+127] == 0);
    }
}

// The two test processes deliberately use the same client, module, slot
// and first local ticket. Reserve [1,32] before launch, [33,33] on restart.
void capture() {
    Run f;
    f.range = {1,32};
    f.connect();
    CHECK(f.start().status == Status::Pending);
    f.pump();
    CHECK(f.requests == 1 && f.live.ticket.sequence == 1 && f.live.context >> 16 == 1);
    for (unsigned i = 0; i < 12; ++i) std::printf("%02x", unsigned(f.response[i]));
    std::puts("");
}

void restart(const char *hex) {
    CHECK(std::strlen(hex) == 24);
    Run f(12);
    f.range = {33,33};
    f.connect();
    CHECK(f.start().status == Status::Pending);
    f.pump();
    CHECK(f.requests == 1 && f.live.ticket.sequence == 1 && f.live.ticket.epoch == 12);
    uint8_t fresh[12]{};
    std::memcpy(fresh, f.response, sizeof(fresh));
    for (unsigned i = 0; i < 12; ++i) {
        unsigned v = 0;
        CHECK(std::sscanf(hex+2*i, "%2x", &v) == 1);
        f.response[i] = uint8_t(v);
    }
    CHECK(gkcdsp::detail::get(f.response,8) == (uint64_t(1) << 16 | 0x701));
    f.send();
    CHECK(f.session.poll(3) == Status::Stale && f.session.pending() && !f.retires);
    CHECK(!f.session.result().data && f.live.context >> 16 == 33);
    std::memcpy(f.response, fresh, sizeof(fresh));
    f.send();
    CHECK(f.session.poll(4) == Status::Verified && f.retires == 1);
    const auto probes = f.probes;
    CHECK(f.start(5).status == Status::Unavailable && f.session.drain());
    f.pump();
    CHECK(probes && !f.session.result().data && !f.session.draining());
    for (unsigned i = 0; i < 64; ++i) {
        CHECK(f.session.attach(13, 6+i) == Status::Unavailable);
        CHECK(f.start(6+i).status == Status::Unavailable && !f.session.pending());
    }
    // Reconstructing a session cannot give the exhausted port a new range.
    DotSession retry(f.port.channel(), app, 11);
    const auto state = retry.attach(12, 70);
    if (state != Status::Unavailable || f.probes != probes)
        std::fprintf(stderr, "exhausted port: %u extra probes, ready=%d\n",
                     f.probes - probes, state == Status::Ready);
    CHECK(state == Status::Unavailable && f.probes == probes);
    CHECK(f.pins == 1 && f.publishes == 1 && f.requests == 1);

    Run freshPort(13);
    freshPort.range = {65,65};
    freshPort.connect();
    CHECK(freshPort.start().status == Status::Pending && freshPort.live.context >> 16 == 65);
    freshPort.pump();
    freshPort.send();
    CHECK(freshPort.session.poll(3) == Status::Verified && freshPort.retires == 1);
    std::puts("icdsp: PASS (fresh process rejected prior response, range exhaustion before pin)");
}

// Run last. These independent links share the process-wide allocator.
void sharedLimit() {
    using gkcdsp::detail::kLastSequence;
    Run queued(14);
    queued.range = {kLastSequence-2, kLastSequence-1};
    queued.connect();
    queued.tx.fill(queued.host.channel[0].lcid);
    CHECK(queued.start().status == Status::Pending && queued.host.tx_blocked == 1);
    CHECK(queued.live.context >> 16 == kLastSequence-2 && !queued.requests);

    Run last(15);
    last.range = {kLastSequence, kLastSequence};
    last.connect();
    CHECK(last.start().status == Status::Pending && last.live.context >> 16 == kLastSequence);
    last.pump();
    // Both calls already have valid IDs. Exhaustion must not block a TX
    // retry, receive, or retirement, even after the allocator skipped a slot.
    queued.pump();
    CHECK(queued.session.poll(3) == Status::Pending);
    queued.pump();
    CHECK(queued.requests == 1 && last.requests == 1);
    queued.send();
    last.send();
    CHECK(queued.session.poll(4) == Status::Verified && last.session.poll(4) == Status::Verified);

    Run *ports[] = {&queued, &last};
    for (auto *p : ports) {
        const auto probes = p->probes;
        // Global exhaustion fails in FastRpc::begin before pin or send.
        const auto sub = p->start(5);
        CHECK(sub.status == Status::Unavailable && !sub.ticket.epoch && !sub.ticket.sequence);
        CHECK(!p->session.pending() && !p->session.draining() && !p->session.drain());
        CHECK(!p->session.result().data && !p->stops && !p->deviceOwned);
        CHECK(p->pins == 1 && p->publishes == 1 && p->retires == 1 && p->returns == 1);
        DotSession retry(p->port.channel(), app, p->expectedEpoch-1);
        const auto state = retry.attach(p->expectedEpoch, 6);
        if (state != Status::Unavailable || p->probes != probes)
            std::fprintf(stderr, "48-bit limit: %u extra probes, ready=%d\n",
                         p->probes - probes, state == Status::Ready);
        CHECK(state == Status::Unavailable && p->probes == probes);
    }
    std::puts("icdsp: PASS (shared 48-bit limit, in-flight TX retry and exhausted reattach)");
}

void shortFifo() {
    // GLINK sends atomically. A 40-byte SMQ envelope needs 16 more bytes
    // for the data header. Short space permits at most one READ_NOTIF.
    for (unsigned room = 0; room <= 56; room += 8) {
        Run f;
        f.connect();
        f.tx.fill(f.host.channel[0].lcid, room);
        const auto before = f.tx.head;
        CHECK(f.start().status == Status::Pending);
        // The owner may poll the link on unrelated wakes while the peer
        // leaves TX untouched. GLINK clears notify_sent on every link poll.
        for (unsigned n = 0; n < 256; ++n) {
            CHECK(qcom_glink_poll(&f.host) == 0);
            CHECK(f.session.poll(3) == Status::Pending && f.publishes == 1);
        }
        const bool fits = room == 56;
        CHECK(f.host.tx_blocked == unsigned(!fits));
        CHECK(f.tx.head == (before + (fits ? 56 : 8)) % sizeof(f.tx.data));
        CHECK(gkcdsp::detail::get(f.tx.data + before, 2) ==
              (fits ? QCOM_GLINK_TX_DATA : QCOM_GLINK_READ_NOTIF));
        f.pump();
        CHECK(f.requests == unsigned(fits));
        CHECK(f.session.poll(4) == Status::Pending);
        f.pump();
        CHECK(f.requests == 1 && f.pins == 1 && f.publishes == 1);
        f.send();
        CHECK(f.session.poll(5) == Status::Verified && f.returns == 1);
        CHECK(!f.host.dropped && !f.peer.dropped);
    }
    std::puts("icdsp: PASS (0..56 bytes of FIFO space, atomic retry, one publish and one TX)");
}

void partialFifoProgress() {
    // Expose one complete SIGNALS command per peer poll. If each 8-byte
    // read provokes another READ_NOTIF, TX_DATA will never fit.
    for (unsigned room = 0; room < 56; room += 8) {
        Run f;
        f.connect();
        f.tx.fill(f.host.channel[0].lcid, room);
        CHECK(f.start().status == Status::Pending);
        auto &intent = f.host.channel[0].remote[0];
        CHECK(!intent.busy && f.host.tx_blocked == 1);
        // At worst one extra 8-byte notification per 8 bytes of net
        // progress, so 14 reads suffice even with no initial TX space.
        for (unsigned step = 0; step < 14 && !intent.busy; ++step) {
            uint32_t visible = (f.tx.tail + 8) % sizeof(f.tx.data);
            f.peer.rx.head = &visible;
            CHECK(qcom_glink_poll(&f.peer) == 1 && f.tx.tail == visible);
            f.peer.rx.head = &f.tx.head;
            CHECK(qcom_glink_poll(&f.host) == 0);
            CHECK(f.session.poll(3) == Status::Pending);
        }
        CHECK(intent.busy && f.host.tx_blocked <= (56-room)/8);
        f.pump();
        CHECK(f.requests == 1 && f.pins == 1 && f.publishes == 1);
        f.send();
        CHECK(f.session.poll(4) == Status::Verified && f.returns == 1);
        CHECK(!f.host.dropped && !f.peer.dropped);
    }
    // Leave the peer stopped across several timeouts. Even after the
    // notification reserve is exhausted, retry only once per new frame.
    {
        Run f;
        f.connect();
        f.tx.fill(f.host.channel[0].lcid);
        for (unsigned i = 0; i < 4; ++i) {
            const auto now = 2 + 20*i;
            CHECK(f.start(now).status == Status::Pending);
            for (unsigned n = 0; n < 256; ++n) {
                CHECK(qcom_glink_poll(&f.host) == 0);
                CHECK(f.session.poll(now+1) == Status::Pending);
            }
            CHECK(f.host.tx_blocked == i+1 && f.publishes == i+1);
            CHECK(f.session.poll(now+10) == Status::TimedOut && f.unsent == i+1);
            f.quietNow = true;
            CHECK(f.session.drain() && f.returns == i+1);
        }
        f.pump();
        CHECK(!f.requests && f.start(82).status == Status::Pending);
        f.pump();
        CHECK(f.requests == 1 && f.pins == 5 && f.publishes == 5);
        f.send();
        CHECK(f.session.poll(83) == Status::Verified && f.returns == 5);
    }
    // No TX progress at all. A cached wait must not hide revocation.
    Run f;
    f.connect();
    f.tx.fill(f.host.channel[0].lcid);
    CHECK(f.start().status == Status::Pending && f.host.tx_blocked == 1);
    f.valid = false;
    CHECK(f.session.poll(3) == Status::Unavailable && f.unsent == 1);
    f.pump();
    f.drain();
    CHECK(!f.requests && !f.retires && f.returns == 1);
    std::puts("icdsp: PASS (8-byte peer reads make TX progress, revocation while blocked)");
}

// Each case runs once per process. Keep these additional peer pairs off
// the stack, which already holds the inlined replay fixtures under ASan.
void overlappingCalls() {
    // One serialized owner per link. Retry a busy session without touching
    // either mapping or extending the deadline of the original invocation.
    static Run a, b(12);
    a.connect();
    b.connect();
    const auto first = a.start();
    a.pump();
    CHECK(first.status == Status::Pending && a.requests == 1);
    uint8_t old[12];
    std::memcpy(old, a.response, sizeof(old));
    CHECK(b.start(7).status == Status::Pending);
    b.pump();
    CHECK(b.requests == 1 && b.live.context != a.live.context);
    const auto probes = a.probes;
    for (unsigned i = 0; i < 64; ++i) {
        const auto busy = a.start(11);
        CHECK(busy.status == Status::Busy && !busy.ticket.epoch && !busy.ticket.sequence);
    }
    CHECK(a.probes == probes && a.pins == 1 && a.publishes == 1);
    CHECK(a.session.poll(12) == Status::TimedOut && a.deviceOwned);
    b.send();
    CHECK(b.session.poll(12) == Status::Verified && b.retires == 1);
    CHECK(!a.retires && !a.returns && !a.session.result().data);
    a.drain();
    const auto next = a.start(14);
    CHECK(next.status == Status::Pending && next.ticket.sequence == first.ticket.sequence+1);
    a.pump();
    CHECK(a.requests == 2 && a.live.context != gkcdsp::detail::get(old,8));
    const auto fresh = a.live.context;
    std::memcpy(a.response, old, sizeof(old));
    a.send();
    std::memcpy(a.response, b.response, sizeof(old));
    a.send();
    gkcdsp::detail::put(a.response, fresh, 8);
    a.send();
    for (unsigned i = 0; i < 2; ++i) {
        CHECK(a.session.poll(15+i) == Status::Stale && a.session.pending());
        CHECK(a.deviceOwned && !a.retires && a.returns == 1 && !a.session.result().data);
    }
    CHECK(a.session.poll(17) == Status::Verified && a.retires == 1 && a.returns == 2);
    const auto idle = a.probes;
    for (unsigned i = 0; i < 256; ++i)
        CHECK(a.session.poll(18+i) == Status::Ready && a.session.result().size == 128);
    CHECK(a.probes == idle && a.stops == 1 && a.requests == 2 && a.pins == 2);
    std::puts("icdsp: PASS (overlap, busy, independent retirement, stale and cross-link replies, idle)");
}

void waitingIntent() {
    static Run f;
    f.connect(true);
    const auto before = sendAttempts;
    CHECK(f.start().status == Status::Pending && f.host.channel[0].intent_asked);
    const auto probes = f.probes;
    for (unsigned i = 0; i < 256; ++i) {
        CHECK(qcom_glink_poll(&f.host) == 0);
        CHECK(f.session.poll(3) == Status::Pending);
    }
    CHECK(f.probes == probes+256 && f.host.intents.requests_tx == 1 && !f.requests);
    std::fprintf(stderr, "icdsp: send attempts for 1 request + 256 unchanged polls = %u\n",
                 sendAttempts-before);
    CHECK(sendAttempts == before+1);
    f.pump();
    CHECK(f.host.intents.ack_refused == 1 && !f.host.channel[0].intent_asked);
    CHECK(f.session.poll(4) == Status::Pending && f.host.intents.requests_tx == 2);
    qcom_glink_channel_rx_ready(&f.peer, f.remote);
    f.pump();
    CHECK(f.session.poll(5) == Status::Pending);
    f.pump();
    CHECK(f.requests == 1 && f.publishes == 1 && sendAttempts == before+3);
    f.send();
    CHECK(f.session.poll(6) == Status::Verified && f.retires == 1);

    static Run revoked;
    revoked.connect(true);
    CHECK(revoked.start().status == Status::Pending && revoked.host.channel[0].intent_asked);
    revoked.valid = false;
    CHECK(revoked.session.poll(3) == Status::Unavailable && revoked.unsent == 1);
    revoked.drain();
    CHECK(!revoked.requests && !revoked.retires);
}

void inheritedIntent() {
    // An intent request belongs to the GLINK channel. It can still be
    // outstanding after the unsent application call was cancelled and drained.
    static Run f;
    f.connect(true);
    auto &ch = f.host.channel[0];
    const auto first = f.start();
    CHECK(first.status == Status::Pending && ch.intent_asked);
    CHECK(f.session.cancel(first.ticket, 3) == Status::Cancelled && f.unsent == 1);
    f.drain();
    CHECK(ch.intent_asked && f.host.intents.requests_tx == 1);
    const auto before = sendAttempts;
    CHECK(f.start(14).status == Status::Pending && f.publishes == 2);
    const auto probes = f.probes;
    for (unsigned i = 0; i < 256; ++i) {
        CHECK(qcom_glink_poll(&f.host) == 0);
        CHECK(f.session.poll(15) == Status::Pending && !f.session.result().data);
    }
    CHECK(f.probes == probes+256 && f.host.intents.requests_tx == 1 && !f.requests);
    std::fprintf(stderr, "icdsp: inherited intent, send attempts with 256 unchanged polls = %u\n",
                 sendAttempts-before);
    CHECK(sendAttempts == before+1);
    f.pump();
    CHECK(f.host.intents.ack_refused == 1 && !ch.intent_asked);
    qcom_glink_channel_rx_ready(&f.peer, f.remote);
    f.pump();
    CHECK(f.session.poll(16) == Status::Pending && sendAttempts == before+2);
    f.pump();
    CHECK(f.requests == 1 && f.pins == 2 && f.publishes == 2 && f.returns == 1);
    f.send();
    CHECK(f.session.poll(17) == Status::Verified && f.retires == 1 && f.returns == 2);
    CHECK(!f.host.dropped && !f.peer.dropped);
}

template<bool congested> void returnedIntent() {
    // The peer can deliver the reply before a deferred RX_DONE_W_REUSE.
    // Returning its sole intent does not clear an outstanding intent request.
    static Run f(11, 1);
    f.connect();
    auto &ch = f.host.channel[0];
    CHECK(f.start().status == Status::Pending);
    f.rx.fill(f.remote->lcid);
    CHECK(qcom_glink_poll(&f.peer) == 1 && f.requests == 1 && f.peer.done_deferred);
    CHECK(qcom_glink_poll(&f.host) > 0 && ch.remote[0].busy);
    CHECK(qcom_glink_send(&f.peer, f.remote, f.response, 12) == QcomGlinkOk);
    CHECK(qcom_glink_poll(&f.host) == 1 && f.session.poll(3) == Status::Verified);
    CHECK(f.start(4).status == Status::Pending && ch.intent_asked);
    const auto tail = f.rx.tail;
    CHECK(qcom_glink_poll(&f.peer) > 0 && f.peer.done_retried == 1);
    CHECK(gkcdsp::detail::get(f.rx.data+tail, 2) == QCOM_GLINK_RX_DONE_W_REUSE);
    uint32_t visible = (tail+8) % sizeof(f.rx.data);
    f.host.rx.head = &visible;
    CHECK(qcom_glink_poll(&f.host) == 1 && ch.intent_asked && !ch.remote[0].busy);
    // The newly available slot is usable, but TX_DATA still needs 56 bytes.
    // Waiting for space must not turn back into waiting for the delayed ACK.
    if (congested) {
        f.tx.fill(ch.lcid, 48);
        CHECK(f.session.poll(5) == Status::Pending && !ch.remote[0].busy && f.host.tx_blocked == 1);
        CHECK(qcom_glink_poll(&f.peer) > 0 && ch.intent_asked && f.requests == 1);
        CHECK(f.session.poll(6) == Status::Pending && ch.remote[0].busy && ch.intent_asked);
    } else {
        CHECK(f.session.poll(5) == Status::Pending && ch.remote[0].busy && ch.intent_asked);
    }
    f.host.rx.head = &f.rx.head;
    f.pump();
    CHECK(f.requests == 2 && f.publishes == 2 && !f.host.dropped && !f.peer.dropped);
    f.send();
    CHECK(f.session.poll(congested ? 7 : 6) == Status::Verified && f.retires == 2);
    std::printf("icdsp: PASS (intent reuse before ACK, FIFO pressure=%d)\n", int(congested));
}

void deadlineBursts() {
    Run f;
    f.connect();
    uint64_t old = 0;
    for (unsigned i = 0; i < 32; ++i) {
        const auto now = 2 + 20*i;
        const bool full = i % 2;
        if (full) f.tx.fill(f.host.channel[0].lcid, 48);
        CHECK(f.start(now).status == Status::Pending);
        CHECK(f.live.context > old && f.pins == i+1 && f.publishes == i+1);
        if (!full) {
            f.pump();
            CHECK(f.requests == i/2+1);
            if (old) {
                gkcdsp::detail::put(f.response, old, 8);
                f.send(); // a real earlier context arrives during this invocation
                CHECK(f.session.poll(now+1) == Status::Stale && f.session.pending());
            }
            old = f.live.context;
            gkcdsp::detail::put(f.response, old, 8);
            f.send(); // already queued when the original deadline wins
        }
        CHECK(f.session.poll(now+10) == Status::TimedOut);
        CHECK(f.session.draining() && !f.session.pending() && !f.session.result().data);
        f.pump(); // TX room is available again, even for a never-sent frame
        f.send(); // late packet before quiet must not return the mapping
        for (unsigned n = 0; n < 64; ++n) {
            CHECK(f.start(now+11).status == Status::Busy && !f.session.drain());
            CHECK(f.session.poll(now+11) == Status::Busy && f.deviceOwned);
        }
        CHECK(f.stops == i+1 && f.unsent == (i+1)/2 && !f.retires && f.returns == i);
        CHECK(f.requests == i/2+1 && f.pins == i+1 && f.publishes == i+1);
        f.quietNow = true;
        CHECK(f.session.drain() && !f.session.drain() && f.returns == i+1);
        f.quietNow = false;
    }
    CHECK(f.start(642).status == Status::Pending);
    f.pump();
    CHECK(f.requests == 17 && f.live.context > old);
    f.send();
    CHECK(f.session.poll(643) == Status::Verified && f.retires == 1 && f.returns == 33);
    CHECK(!f.host.dropped && !f.peer.dropped);

    // Four replies fit. The fifth invalidates the endpoint, even when a
    // matching reply is already queued. Repeated retries cannot revive it.
    for (unsigned depth = 4; depth <= 5; ++depth) {
        CHECK(f.start(650+depth).status == Status::Pending);
        f.pump();
        for (unsigned j = 0; j < depth; ++j) f.send();
        CHECK(f.session.poll(651+depth) == (depth == 4 ? Status::Verified : Status::Unavailable));
    }
    CHECK(f.stops == 33 && f.retires == 2 && !f.session.result().data && !f.session.drain());
    f.quietNow = true;
    CHECK(f.session.drain() && f.returns == 35);
    for (unsigned n = 0; n < 256; ++n) {
        CHECK(f.start(657).status == Status::Unavailable);
        CHECK(f.session.poll(657) == Status::Unavailable && !f.session.drain());
    }
    CHECK(f.pins == 35 && f.publishes == 35 && f.requests == 19 && f.stops == 33);
    std::puts("icdsp: PASS (32 deadlines, late replies, drain retries, RX depth 4/5 and offline retries)");
}

void reopen() {
    Run old;
    old.range = {256,256};
    old.connect();
    CHECK(old.start().status == Status::Pending);
    old.pump();
    old.send(); // already queued at the adapter, still awaiting session poll

    // C has no initiated-close API. Feed CLOSE and OPEN through the real
    // receiver in one poll, then acknowledge the host's new OPEN.
    auto &rx = old.rx;
    const auto cid = old.remote->lcid;
    rx.command(QCOM_GLINK_CLOSE, cid);
    rx.command(QCOM_GLINK_OPEN, cid, sizeof(Binding::service));
    for (size_t i = 0; i < gkcdsp::detail::roundUp(sizeof(Binding::service), 8); ++i) {
        rx.data[rx.head] = i < sizeof(Binding::service) ? uint8_t(Binding::service[i]) : 0;
        rx.head = (rx.head + 1) % sizeof(rx.data);
    }
    auto &channel = old.host.channel[0];
    CHECK(qcom_glink_poll(&old.host) == 2 && !channel.up && channel.open_sent);
    rx.command(QCOM_GLINK_OPEN_ACK, channel.lcid);
    CHECK(qcom_glink_poll(&old.host) == 1 && channel.up);
    CHECK(old.session.poll(3) == Status::Unavailable && !old.retires && !old.unsent);
    CHECK(!old.session.drain() && !old.returns && old.deviceOwned);
    old.drain();
    CHECK(!old.port.registerChannel() && old.session.attach(12, 14) == Status::Unavailable);
    DotSession retry(old.port.channel(), app, 10);
    CHECK(retry.attach(11, 14) == Status::Unavailable);
    CHECK(old.pins == 1 && old.publishes == 1 && old.returns == 1);

    Run fresh(12);
    fresh.range = {257,257};
    fresh.connect();
    CHECK(fresh.start().status == Status::Pending);
    fresh.pump();
    CHECK(fresh.live.ticket.sequence == 1 && fresh.live.context >> 16 == 257);
    std::memcpy(fresh.response, old.response, 12);
    fresh.send();
    CHECK(fresh.session.poll(3) == Status::Stale && !fresh.retires && fresh.deviceOwned);
    gkcdsp::detail::put(fresh.response, fresh.live.context, 8);
    fresh.send();
    CHECK(fresh.session.poll(4) == Status::Verified && fresh.returns == 1);
    std::puts("icdsp: PASS (CLOSE/OPEN invalidates queued reply, fresh epoch rejects old context)");
}

void ownership() {
    // CLOSE was visible before publication, or arrived during the sync.
    for (unsigned during = 0; during < 2; ++during) {
        Run f;
        f.connect();
        f.closeOnPublish = during;
        if (!during) f.rx.command(QCOM_GLINK_CLOSE, f.remote->lcid);
        CHECK(f.start().status == Status::Pending && f.tx.head == f.tx.tail);
        CHECK(f.publishes == during);
        CHECK(qcom_glink_poll(&f.host) > 0);
        CHECK(f.session.poll(3) == Status::Unavailable);
        f.drain();
        CHECK(f.unsent == 1 && !f.requests);
    }
    // A deferred first publish must still respect deadline and revocation.
    for (unsigned expired = 0; expired < 2; ++expired) {
        Run f;
        f.connect();
        f.rx.command(QCOM_GLINK_SIGNALS, f.remote->lcid);
        CHECK(f.start().status == Status::Pending && !f.publishes);
        f.pump();
        if (!expired) f.valid = false;
        CHECK(f.session.poll(expired ? 12 : 3) == (expired ? Status::TimedOut : Status::Unavailable));
        f.drain();
        CHECK(f.pins == 1 && f.unsent == 1 && !f.publishes && !f.requests);
    }
    // Full TX FIFO with a valid remote intent. Once the deadline expires,
    // freeing space must not retry the cancelled envelope.
    {
        Run f;
        f.connect();
        f.tx.fill(f.host.channel[0].lcid);
        CHECK(f.start().status == Status::Pending && f.host.tx_blocked);
        f.pump(); // FIFO space is available before the next session poll
        CHECK(!f.requests && qcom_glink_tx_avail(&f.host.tx) >= 56);
        CHECK(f.session.poll(12) == Status::TimedOut);
        f.pump();
        f.drain();
        CHECK(f.unsent == 1 && !f.requests && !f.retires);
    }
    // Once TX_DATA is in the FIFO, cancellation may precede peer receipt.
    // RX_DONE, a late reply and repeated drains cannot return the mapping.
    {
        Run f;
        f.connect();
        const auto sub = f.start();
        CHECK(sub.status == Status::Pending && !f.requests);
        CHECK(f.session.cancel(sub.ticket, 3) == Status::Cancelled);
        CHECK(!f.unsent && !f.session.drain());
        f.pump();
        CHECK(f.requests == 1 && !f.host.channel[0].remote[0].busy);
        f.send();
        f.device[0] = 0x77; // late writer, even after the reply
        CHECK(!f.session.drain() && !f.returns && f.page[0] == 0xa5);
        f.drain();
        CHECK(!f.retires && f.page[0] == 0x77 && f.returns == 1);
        CHECK(f.start(14).status == Status::Pending);
        f.pump();
        f.send();
        CHECK(f.session.poll(15) == Status::Verified && f.returns == 2);
    }
    std::puts("icdsp: PASS (CLOSE before/during publish, expiry, revocation, cancel, split memory views)");
}

void deferredReturn(bool reuse) {
    Run f;
    if (!reuse) f.peer.features = 0;
    f.connect();
    CHECK(bool(f.host.features & QCOM_GLINK_FEATURE_INTENT_REUSE) == reuse);
    CHECK(f.start().status == Status::Pending);
    f.pump();
    CHECK(qcom_glink_send(&f.peer, f.remote, f.response, 12) == QcomGlinkOk);
    f.tx.fill(f.host.channel[0].lcid);
    CHECK(qcom_glink_poll(&f.host) == 1 && f.host.done_deferred == 1);
    // The CPU image can be synchronized independently. Leave RX_DONE to the
    // link owner, preserving its priority over the next application request.
    CHECK(f.session.poll(3) == Status::Verified && f.returns == 1);
    CHECK(qcom_glink_poll(&f.peer) > 0 && f.tx.head == f.tx.tail);
    CHECK(f.start(4).status == Status::Pending && f.tx.head == f.tx.tail && f.publishes == 1);
    f.pump();
    CHECK(f.host.done_retried == 1 && f.requests == 1 && f.retires == 1);
    CHECK(f.session.poll(5) == Status::Pending);
    f.pump();
    CHECK(f.requests == 2 && f.publishes == 2);
    f.send();
    CHECK(f.session.poll(6) == Status::Verified && f.returns == 2);
    CHECK(f.host.rx_data == 2 && !f.host.dropped && !f.peer.dropped);
    std::printf("icdsp: PASS (deferred GLINK intent before next TX, reuse=%d)\n", int(reuse));
}

void deferredAck() {
    Run f;
    f.connect();
    // All fixed intents are already advertised. The requested-intent ACK
    // must be retried once when space becomes available, even on refusal.
    f.tx.fill(f.host.channel[0].lcid);
    f.rx.command(QCOM_GLINK_RX_INTENT_REQ, f.remote->lcid, 40);
    CHECK(qcom_glink_poll(&f.host) == 1 && f.host.reply_due && f.host.reply_deferred == 1);
    CHECK(qcom_glink_poll(&f.peer) > 0 && f.tx.head == f.tx.tail);
    CHECK(f.start().status == Status::Pending && f.tx.head == f.tx.tail && !f.publishes);
    f.pump();
    CHECK(!f.host.reply_due && f.host.reply_retried == 1 && f.peer.intents.ack_refused == 1);
    CHECK(!f.requests && f.session.poll(3) == Status::Pending);
    f.pump();
    CHECK(f.requests == 1 && f.publishes == 1);
    f.send();
    CHECK(f.session.poll(4) == Status::Verified && f.returns == 1);
    // Repeat with a published envelope already blocked on the same FIFO.
    // Freeing space may not let the retry pass an outstanding control ACK.
    f.tx.fill(f.host.channel[0].lcid);
    CHECK(f.start(5).status == Status::Pending && f.publishes == 2);
    f.rx.command(QCOM_GLINK_RX_INTENT_REQ, f.remote->lcid, 40);
    CHECK(qcom_glink_poll(&f.host) == 1 && f.host.reply_due && f.host.reply_deferred == 2);
    CHECK(qcom_glink_poll(&f.peer) > 0 && f.tx.head == f.tx.tail);
    CHECK(f.session.poll(6) == Status::Pending && f.tx.head == f.tx.tail);
    const auto ack = f.tx.head;
    CHECK(qcom_glink_poll(&f.host) == 0 && !f.host.reply_due && f.host.reply_retried == 2);
    CHECK(gkcdsp::detail::get(f.tx.data+ack, 2) == QCOM_GLINK_RX_INTENT_REQ_ACK);
    const auto data = f.tx.head;
    CHECK(f.session.poll(7) == Status::Pending && f.publishes == 2);
    CHECK(gkcdsp::detail::get(f.tx.data+data, 2) == QCOM_GLINK_TX_DATA);
    f.pump();
    CHECK(f.requests == 2 && f.peer.intents.ack_refused == 2);
    f.send();
    CHECK(f.session.poll(8) == Status::Verified && f.returns == 2);
    std::puts("icdsp: PASS (deferred intent request ACK before first TX)");
}

void failures() {
    for (unsigned i = 0; i < 6; ++i) {
        Run f;
        f.connect();
        f.mapped = i != 0;
        f.synced = i != 1;
        f.fenced = i != 2;
        CHECK(f.start().status == (i < 2 ? Status::Unavailable : Status::Pending));
        f.pump();
        if (i < 2) {
            CHECK(!f.requests && f.publishes == i);
        } else {
            f.send();
            if (i == 3) f.valid = false;
            if (i == 4) for (unsigned j = 0; j < 4; ++j) f.send(); // queue overflow
            if (i == 5) {
                // A peer CLOSE on the in-memory FIFO overrides a queued reply.
                CHECK(f.rx.tail == f.rx.head);
                f.rx.command(QCOM_GLINK_CLOSE, f.remote->lcid);
                CHECK(qcom_glink_poll(&f.host) >= 1);
            }
            CHECK(f.session.poll(3) == Status::Unavailable && f.retires == (i == 2));
        }
        f.drain();
        CHECK(f.unsent == (i < 2));
    }
    Run f;
    f.connect();
    const auto sub = f.start();
    f.pump();
    CHECK(f.session.cancel(sub.ticket, 3) == Status::Cancelled);
    f.send();
    f.drain();
    CHECK(!f.unsent);
    CHECK(f.start(14).status == Status::Pending);
    f.pump();
    CHECK(f.session.poll(15) == Status::Pending && !f.retires);
    f.send();
    CHECK(f.session.poll(16) == Status::Verified && f.retires == 1);
}
} // namespace

int main(int argc, char **argv) {
    if (argc == 2 && !std::strcmp(argv[1], "capture")) { capture(); return 0; }
    if (argc == 3 && !std::strcmp(argv[1], "restart")) { restart(argv[2]); return 0; }
    CHECK(argc == 1);
    gates();
    preSend();
    replay();
    segments();
    backpressure();
    shortFifo();
    partialFifoProgress();
    overlappingCalls();
    returnedIntent<false>();
    returnedIntent<true>();
    waitingIntent();
    inheritedIntent();
    deadlineBursts();
    reopen();
    ownership();
    deferredReturn(true);
    deferredReturn(false);
    deferredAck();
    failures();
    sharedLimit();
    std::puts("icdsp: PASS (two in-memory GLINK peers, 32 wrapped FIFO exchanges, "
              "fragmentation, intent reuse, cancellation, loss, short writes and drain)");
}
