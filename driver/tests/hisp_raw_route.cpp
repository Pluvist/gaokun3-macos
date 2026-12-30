// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "Camera/CameraRawRoute.h"
#include "camera_raw_fixture.h"
#include <type_traits>

using namespace gkcam::slots;
static_assert(!std::is_copy_constructible_v<CameraRawRoute>);
static_assert(!std::is_move_constructible_v<CameraRawRoute>);
static_assert(rdiDone(32, 0) && rdiDone(0, 1) && !rdiDone(31, 2));

namespace {
enum class Fault {
    None, Dma, Sync, Hold, Disconnect, Changed, Short, Interlock, Release,
    Denied, Lease, Dark, Sink, DisconnectAtCommit
};

struct Replay {
    Backend source;
    CameraRawRoute route{{this, perform, deliver, prepare}, {this, fact, confirm, sample, copy}, 7};
    dcci::HudStats hud{};
    Fault fault = Fault::None;
    bool held = false, blocked = false, quiet = false;
    unsigned copies = 0, releases = 0, commits = 0, samples = 0, phase = 0;
    Bytes privateCopy, slots[2];

    Replay() {
        hud.stage = 9;
        hud.front_hi846 = 0x846; hud.front_s5k4h7 = -1;
        hud.rear_ov13b10 = 0x560d42; hud.rear_s5k3l6 = -1;
        route.setConnected(true);
        route.setAwake(true);
    }
    static bool perform(void *ctx, const SessionRoute &r, const Mode &m, SessionOp op) {
        auto &f = *static_cast<Replay *>(ctx);
        if (op == SessionOp::Stop) assert(!f.held || f.fault == Fault::Release);
        if (op == SessionOp::PowerOff || op == SessionOp::LedOff ||
            op == SessionOp::Release) assert(!f.held);
        return Backend::call(&f.source, r, m, op);
    }
    static bool prepare(void *ctx, const SessionRoute &r, const Mode &m, RawBoundary &b) {
        auto &f = *static_cast<Replay *>(ctx);
        return Backend::arm(&f.source, r, m, b);
    }
    static bool fact(void *ctx, const SlotBoundary &b, RouteFact k) {
        auto &f = *static_cast<Replay *>(ctx);
        assert(b.access.lease == f.source.access.lease && b.access.generation == f.route.id());
        if (k == RouteFact::Started) {
            assert(b.priorSeq == f.source.sequence && b.startNs == f.source.mark);
            f.quiet = false;
            return true;
        }
        assert(f.source.owned && f.source.lit && f.source.stopped);
        if (k == RouteFact::Quiesced) return f.quiet = true;
        assert(f.quiet);
        if (f.blocked) return false;
        f.held = false;
        return true;
    }
    static bool confirm(void *ctx, const SlotTicket &t, SlotFact k) {
        auto &f = *static_cast<Replay *>(ctx);
        assert(t.generation == f.route.id() && t.lease == f.source.access.lease);
        assert(t.sequence == f.source.sequence && t.bytes == f.source.bytes.size());
        switch (k) {
        case SlotFact::DmaComplete: assert(f.phase++ == 0); return f.fault != Fault::Dma;
        case SlotFact::CpuSynchronized: assert(f.phase++ == 1); return f.fault != Fault::Sync;
        case SlotFact::Hold:
            assert(f.phase++ == 2 && !f.held);
            return f.held = f.fault != Fault::Hold;
        case SlotFact::Interlocked:
            assert(f.held && f.samples == 2);
            return f.fault != Fault::Interlock;
        case SlotFact::Release:
            assert(f.held && f.source.owned && f.source.lit);
            ++f.releases;
            if (f.fault == Fault::Release) return false;
            f.held = false;
            return true;
        }
        return false;
    }
    static bool sample(void *ctx, const SlotTicket &, Sample &out) {
        auto &f = *static_cast<Replay *>(ctx);
        assert(f.held && f.samples < 2);
        out = f.samples++ ? f.source.publication.after : f.source.publication.before;
        if (f.samples == 2 && f.fault == Fault::Changed) ++out.page.frameSeq;
        if (f.fault == Fault::Denied) out.access.authorized = false;
        if (f.fault == Fault::Dark) out.access.ledLit = false;
        if (f.fault == Fault::Lease) ++out.access.lease;
        return true;
    }
    static RawCopy copy(void *ctx, const SlotTicket &t) {
        auto &f = *static_cast<Replay *>(ctx);
        assert(f.held && f.samples == 1);
        ++f.copies;
        assert(!f.route.reserve(t.generation, 1 - t.slot).generation);
        if (f.fault == Fault::Disconnect) f.route.setConnected(false);
        assert(f.slots[t.slot].size() == t.bytes);
        f.privateCopy = f.slots[t.slot];
        return {f.privateCopy.data(), f.privateCopy.size() - (f.fault == Fault::Short)};
    }
    static bool deliver(void *ctx, const SessionRoute &r, const CameraOutput &o) {
        auto &f = *static_cast<Replay *>(ctx);
        assert(f.held && f.source.owned && f.source.lit && f.source.allowed);
        assert(o.key.generation == r.id && o.key.sensor == r.module);
        assert(o.key.sequence == f.source.sequence && o.key.hostNs == f.source.publication.before.page.frameTimestampNs);
        assert(o.image.width == (r.camera ? 2104u : 1632u) && o.applied.kelvin);
        assert(!f.route.reserve(r.id, 1).generation);
        if (f.fault == Fault::Sink) return false;
        ++f.commits;
        if (f.fault == Fault::DisconnectAtCommit) f.route.setConnected(false);
        return true;
    }
    RdiCompletion next(unsigned slot) {
        phase = samples = 0;
        auto t = route.reserve(route.id(), slot);
        assert(t.generation && !route.reserve(route.id(), 1 - slot).generation);
        source.frame(slot);
        // Distinct, stable physical backing for each test slot. A new frame
        // overwrites the same extent only after reserve has succeeded.
        auto &dst = slots[slot];
        dst.resize(t.bytes);
        std::copy(source.bytes.begin(), source.bytes.end(), dst.begin());
        // Only the chart and page are inputs. No synthetic receipt enters the route.
        source.publication.receipt = nullptr;
        return {t, RdiResult::Success, RawPacking::Csi2Raw10,
                slot ? 32u : 0u, slot ? 0u : 1u, source.publication.before.page};
    }
    void closed() {
        assert(!route.id() && !held && !source.lit && !source.owned);
    }
};

void replay() {
    Replay f;
    auto &r = f.route;
    RdiCompletion old{};
    for (auto pos : {Position::Front, Position::Rear}) {
        const bool rear = pos == Position::Rear;
        Planes out(rear ? 2104 : 1632, rear ? 1560 : 1224);
        auto id = r.start(f.hud, pos);
        assert(id == (rear ? 9u : 8u) && !r.reserve(id, 1).generation);
        for (unsigned slot : {0u, 1u, 0u}) {
            auto e = f.next(slot);
            auto drop = [&](RdiCompletion x) {
                assert(r.complete(x, out.buffer) == SessionSample::Drop && r.id() == id);
            };
            drop(old);
            auto wrong = e;
            --wrong.submitted.generation;
            drop(wrong);
            assert(!r.stop(wrong.submitted.generation) && r.id() == id);
            wrong = e;
            wrong.submitted.camera = rear ? kFront : kRear;
            drop(wrong);
            wrong = e;
            --wrong.submitted.bytes;
            drop(wrong);
            wrong = e;
            ++wrong.submitted.lease;
            drop(wrong);
            wrong = e;
            wrong.submitted.slot ^= 1;
            drop(wrong);
            wrong = e;
            ++wrong.submitted.sequence;
            drop(wrong);
            assert(!f.phase);
            assert(r.complete(e, out.buffer) ==
                   (e.submitted.sequence % 3 == 1 ? SessionSample::First : SessionSample::Next));
            assert(!f.held && f.commits == f.releases && f.commits == f.copies);
            assert(out.y[0] != 73 && out.uv[0] != 73 && out.y[out.w] == 73);
            drop(e);
            old = e;
        }
        assert(r.stop(id));
        f.closed();
    }
    assert(f.commits == 6 && r.lastId() == 9);
}

void wrongSensors() {
    Replay f;
    // Samsung HUD values are four-byte big-endian reads, ID in the high half.
    Detection hit{};
    auto alt = f.hud;
    alt.front_hi846 = -1;
    alt.front_s5k4h7 = 0x487b0000;
    assert(dcci::decodeHud(Position::Front, alt, &hit) == ProbeStatus::Match);
    assert(hit.sensor == Sensor::S5k4h7);
    assert(!f.route.start(alt, Position::Front));
    alt = f.hud;
    alt.rear_ov13b10 = -1;
    alt.rear_s5k3l6 = 0x30c60000;
    assert(dcci::decodeHud(Position::Rear, alt, &hit) == ProbeStatus::Match);
    assert(hit.sensor == Sensor::S5k3l6);
    assert(!f.route.start(alt, Position::Rear));
    alt = f.hud;
    alt.front_s5k4h7 = 0x487b0000; // ambiguous
    assert(dcci::decodeHud(Position::Front, alt, &hit) == ProbeStatus::Conflict);
    assert(!f.route.start(alt, Position::Front));
    assert(!f.source.armed && f.route.lastId() == 7);
    f.closed();
}

void restartAndReuse() {
    Replay f;
    auto &r = f.route;
    Planes out(1632, 1224);
    const auto oldId = r.start(f.hud, Position::Front);
    auto cancelled = f.next(0);
    auto late = cancelled;
    cancelled.result = RdiResult::Cancelled;
    f.blocked = true;
    assert(r.complete(cancelled, out.buffer) == SessionSample::Drop);
    assert(r.id() == oldId && !r.start(f.hud, Position::Front));
    f.blocked = false;
    assert(r.stop(oldId));
    f.closed();

    // The cancelled write did not publish. Repeat even its sequence and
    // slot on the new lease, then replay both outcomes from the old request.
    --f.source.sequence;
    const auto id = r.start(f.hud, Position::Front);
    assert(id > oldId);
    auto first = f.next(0);
    assert(first.submitted.sequence == late.submitted.sequence);
    assert(first.submitted.lease != late.submitted.lease);
    const auto *physical = f.slots[0].data();
    const auto unchanged = out.y;
    for (auto foreign : {cancelled, late}) {
        assert(r.complete(foreign, out.buffer) == SessionSample::Drop);
        assert(r.id() == id && !f.phase && !f.commits && out.y == unchanged);
    }
    assert(r.complete(first, out.buffer) == SessionSample::First);
    const Byte oldY = out.y[0];
    auto second = f.next(1);
    assert(f.slots[1].data() != physical);
    assert(r.complete(second, out.buffer) == SessionSample::Next);
    auto third = f.next(0);
    assert(f.slots[0].data() == physical);
    // Change an 8x8 corner in RAW10. The third output must show the new bytes.
    for (size_t row = 0; row < 8; ++row)
        std::fill_n(f.slots[0].data() + row * third.publication.stride, 10, Byte(0));
    const auto y = out.y, uv = out.uv;
    for (auto previous : {second, first, late}) {
        assert(r.complete(previous, out.buffer) == SessionSample::Drop);
        assert(!f.phase && f.copies == 2 && f.commits == 2 && f.releases == 2);
        assert(out.y == y && out.uv == uv);
    }
    assert(r.complete(third, out.buffer) == SessionSample::Next);
    assert(out.y[0] < oldY && f.commits == 3 && f.releases == 3);
    assert(r.stop(id));
    f.closed();
}

void exhaustedSequence() {
    Replay f;
    f.source.sequence = UINT64_MAX - 1;
    Planes out(2104, 1560);
    const auto id = f.route.start(f.hud, Position::Rear);
    assert(id);
    const auto last = f.next(0);
    assert(last.submitted.sequence == UINT64_MAX);
    assert(f.route.complete(last, out.buffer) == SessionSample::First);
    assert(f.commits == 1 && f.releases == 1);
    f.closed();
    assert(!f.route.reserve(id, 1).generation);
    assert(f.route.complete(last, out.buffer) == SessionSample::Drop);
    assert(!f.route.start(f.hud, Position::Front));
    f.closed();
}

void staleClock() {
    for (int delta : {-1, 0, 1, 2}) {
        Replay f;
        Planes out(1632, 1224);
        assert(f.route.start(f.hud, Position::Front));
        auto first = f.next(0);
        assert(f.route.complete(first, out.buffer) == SessionSample::First);
        auto e = f.next(1);
        // +1 and +2 postdate the old frame but predate or equal its final
        // observation. New writes here can only start after that observation.
        const auto ns = first.publication.frameTimestampNs + delta;
        e.publication.frameTimestampNs = ns;
        f.source.publication.before.page = f.source.publication.after.page = e.publication;
        const auto y = out.y, uv = out.uv;
        assert(f.route.complete(e, out.buffer) == SessionSample::Drop);
        assert(f.copies == 1 && f.commits == 1 && f.releases == 1);
        assert(out.y == y && out.uv == uv);
        f.closed();
    }
}

// Exercise the underlying two-slot API separately. CameraRawRoute admits
// one outstanding producer write and cannot legitimately issue a pair.
struct PairReplay {
    Backend b;
    CameraSlotOwner owner{{this, routeFact, confirm, sample, copy}};
    Control pages[2]{};
    Bytes slots[2], privateCopy;
    Planes out{1632, 1224};
    unsigned holds = 0, returns = 0;
    uint64_t clock = 400;
    static bool routeFact(void *ctx, const SlotBoundary &boundary, RouteFact) {
        auto &f = *static_cast<PairReplay *>(ctx);
        return boundary.access.generation == f.b.camera.id() && f.b.owned && f.b.lit;
    }
    static bool confirm(void *ctx, const SlotTicket &t, SlotFact k) {
        auto &f = *static_cast<PairReplay *>(ctx);
        assert(t.sequence == f.pages[t.slot].frameSeq && t.bytes == f.slots[t.slot].size());
        if (k == SlotFact::Hold) ++f.holds;
        if (k == SlotFact::Release) ++f.returns;
        return f.b.allowed && f.b.owned && f.b.lit;
    }
    static bool sample(void *ctx, const SlotTicket &t, Sample &out) {
        auto &f = *static_cast<PairReplay *>(ctx);
        out = {f.b.access, ++f.clock, f.pages[t.slot]};
        return true;
    }
    static RawCopy copy(void *ctx, const SlotTicket &t) {
        auto &f = *static_cast<PairReplay *>(ctx);
        f.privateCopy = f.slots[t.slot];
        return {f.privateCopy.data(), f.privateCopy.size()};
    }
    static bool sink(void *ctx, const Sample &before, const Sample &after,
                     RawCopy raw, const Receipt &proof) {
        auto &f = *static_cast<PairReplay *>(ctx);
        return f.b.camera.submitRaw({before, after, raw, &proof}, f.out.buffer) != SessionSample::Drop;
    }
    void run(const dcci::HudStats &hud) {
        b.camera.setConnected(true);
        b.camera.setAwake(true);
        const auto id = b.camera.startRawHud(hud);
        owner.setConnected(true);
        assert(id && owner.begin({b.access, b.sequence, b.mark}));
        auto first = owner.reserve(id, 0), second = owner.reserve(id, 1);
        assert(first.generation && second.generation);
        for (unsigned i : {0u, 1u}) {
            b.frame(i);
            pages[i] = b.publication.before.page;
            slots[i] = b.bytes;
        }
        b.publication = {};
        b.target = &out.buffer;
        assert(owner.dmaComplete(second) && owner.cpuSynchronized(second));
        assert(!owner.publish(second, pages[1]));
        assert(owner.dmaComplete(first) && owner.cpuSynchronized(first));
        assert(owner.publish(first, pages[0]) && owner.publish(second, pages[1]));
        assert(owner.take(second, sink, this));
        const auto y = out.y, uv = out.uv;
        assert(!owner.take(first, sink, this));
        assert(holds == 2 && returns == 2 && b.delivered == 1);
        assert(y == out.y && uv == out.uv && b.camera.poll(id));
        owner.stop(id);
        assert(owner.drain(id) && b.camera.stop(id));
    }
};

void failures() {
    Planes out(1632, 1224);
    for (auto fault : {Fault::Dma, Fault::Sync, Fault::Hold, Fault::Disconnect, Fault::Changed,
                       Fault::Short, Fault::Interlock, Fault::Denied, Fault::Lease, Fault::Dark,
                       Fault::Sink, Fault::Release, Fault::DisconnectAtCommit}) {
        Replay f;
        f.fault = fault;
        auto id = f.route.start(f.hud, Position::Front);
        auto e = f.next(0);
        f.blocked = fault == Fault::Release;
        const bool committed = f.blocked || fault == Fault::DisconnectAtCommit;
        assert(f.route.complete(e, out.buffer) ==
               (committed ? SessionSample::First : SessionSample::Drop));
        assert(f.commits == unsigned(committed) && f.releases == unsigned(fault > Fault::Hold));
        if (f.blocked) {
            assert(f.held && f.source.lit && f.source.owned && f.route.id() == id);
            assert(!f.route.start(f.hud, Position::Rear) && !f.route.stop(id));
            f.blocked = false;
            assert(f.route.stop(id) && f.releases == 1);
        }
        f.closed();
    }
    for (int i = 0; i < 14; ++i) {
        Replay f;
        assert(f.route.start(f.hud, Position::Front));
        auto e = f.next(0);
        switch (i) {
        case 0: e.packing = RawPacking::Unknown; break;
        case 1: e.result = RdiResult::Cancelled; break;
        case 2: e.result = RdiResult::Failed; break;
        case 3: e.bus1 = 0; break;
        case 4: ++e.publication.frameSeq; break;
        case 5: ++e.publication.stride; break;
        case 6: e.publication.frameTimestampNs = 100; break;
        case 7: f.source.allowed = false; break;
        case 8: f.route.setAwake(false); break;
        case 9: f.route.setConnected(false); break;
        case 10: e.publication.kernelErr = -1; break;
        case 11: e.publication.frameSlot = 1; break;
        case 12: e.result = RdiResult::Unknown; break;
        case 13: e.publication.bayerOrder = 1; break;
        }
        assert(f.route.complete(e, out.buffer) == SessionSample::Drop);
        assert(!f.copies && !f.commits && !f.releases);
        f.closed();
    }
    Replay f;
    f.source.badProfile = true;
    assert(!f.route.start(f.hud, Position::Front));
    f.closed();
    f.source.badProfile = false;
    f.source.badGeneration = true;
    assert(!f.route.start(f.hud, Position::Front));
    f.closed();
}
} // namespace

int main() {
    replay();
    wrongSensors();
    restartAndReuse();
    exhaustedSequence();
    staleClock();
    PairReplay{}.run(Replay{}.hud);
    failures();
    std::puts("HISP: alternate sensors, cancel/restart, slot overwrite, reversed pair and stale clocks passed");
    std::puts("HISP: front/rear RDI0 to RAW ISP, stale events, pins, interlocks and drain passed");
}
