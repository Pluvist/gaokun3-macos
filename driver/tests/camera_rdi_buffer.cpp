// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "Camera/CameraRdiBuffer.h"
#include "camera_raw_fixture.h"
#include <type_traits>
#if defined(__has_feature)
#if __has_feature(address_sanitizer)
#include <sanitizer/asan_interface.h>
#endif
#endif

using namespace gkcam::slots;
static_assert(!std::is_copy_constructible_v<CameraRdiBuffer>);
static_assert(std::is_trivially_copyable_v<RdiSubmission>);

namespace {
enum class Fault {
    None, Dma, Sync, Hold, Revoke, Dark, Changed, Interlock, Release,
    SleepAtSync, SleepAtHold, SleepAfterCopy, SleepAtRelease
};

struct Replay {
    Backend b;
    Bytes mapped = Bytes(kSlotBytes + 64, 0xa7);
    Bytes scratch = Bytes(kSlotBytes + 2, 0xd3);
    CameraRdiBuffer buffer;
    CameraRawRoute &route = buffer.route;
    dcci::HudStats hud{};
    Fault fault{};
    bool held = false;
    unsigned stage = 0, copies = 0, releases = 0, late = 0;
    RdiSubmission cancel{};
    RdiPayload guarded{};
    size_t guardedStride = 0;

    explicit Replay(size_t capacity = kSlotBytes)
        : buffer({this, perform, deliver, prepare}, {this, fact, confirm, sample, nullptr},
                 scratch.data() + 1, capacity) {
        hud.stage = 9;
        hud.front_hi846 = 0x846;
        hud.front_s5k4h7 = -1;
        hud.rear_ov13b10 = 0x560d42;
        hud.rear_s5k3l6 = -1;
        route.setConnected(true);
        route.setAwake(true);
    }

    static bool perform(void *ctx, const SessionRoute &r, const Mode &m, SessionOp op) {
        auto &f = *static_cast<Replay *>(ctx);
        if (f.cancel.ticket().generation && (op == SessionOp::Stop || op == SessionOp::PowerOff)) {
            assert(!f.held && f.b.lit && f.b.owned);
            assert(f.finish(f.cancel, RdiResult::Cancelled) == SessionSample::Drop);
            ++f.late;
        }
        return Backend::call(&f.b, r, m, op);
    }
    static bool prepare(void *ctx, const SessionRoute &r, const Mode &m, RawBoundary &boundary) {
        return Backend::arm(&static_cast<Replay *>(ctx)->b, r, m, boundary);
    }
    static bool deliver(void *ctx, const SessionRoute &r, const CameraOutput &o) {
        auto &f = *static_cast<Replay *>(ctx);
        assert(f.held && f.stage == 7);
        return Backend::deliver(&f.b, r, o);
    }
    static bool fact(void *ctx, const SlotBoundary &s, RouteFact k) {
        auto &f = *static_cast<Replay *>(ctx);
        assert(s.access.generation == f.route.id() && s.access.lease == f.b.access.lease);
        if (k == RouteFact::Started) return true;
        assert(f.b.stopped && f.b.owned && f.b.lit);
        if (k == RouteFact::Drained) f.held = false;
        return true;
    }
    static bool confirm(void *ctx, const SlotTicket &t, SlotFact k) {
        auto &f = *static_cast<Replay *>(ctx);
        assert(t.generation == f.route.id() && t.sequence == f.b.sequence);
        switch (k) {
        case SlotFact::DmaComplete: assert(f.stage++ == 0); return f.fault != Fault::Dma;
        case SlotFact::CpuSynchronized:
            assert(f.stage++ == 1);
            if (f.fault == Fault::SleepAtSync) f.route.setAwake(false);
            return f.fault != Fault::Sync;
        case SlotFact::Hold:
            assert(f.stage++ == 2 && !f.held);
            if (f.fault == Fault::SleepAtHold) f.route.setAwake(false);
            return f.held = f.fault != Fault::Hold;
        case SlotFact::Interlocked:
            assert(f.stage++ == 6 && f.held);
            return f.fault != Fault::Interlock;
        case SlotFact::Release:
            assert(f.held);
            ++f.releases;
            if (f.fault == Fault::SleepAtRelease) f.route.setAwake(false);
            if (f.fault == Fault::Release) return false;
            f.held = false;
            return true;
        }
        return false;
    }
    static bool sample(void *ctx, const SlotTicket &, Sample &out) {
        auto &f = *static_cast<Replay *>(ctx);
        assert(f.held && (f.stage == 3 || f.stage == 4));
#ifdef ASAN_POISON_MEMORY_REGION
        // In the layout tests only the reported payload is readable, and
        // only between the two samples under Hold.
        if (f.guarded.bytesUsed) {
            const auto &p = f.guarded;
            if (f.stage == 3) {
                const auto &c = f.b.publication.before.page;
                for (size_t y = 0; y < c.height; ++y)
                    ASAN_UNPOISON_MEMORY_REGION(f.mapped.data() + p.dataOffset + y * f.guardedStride,
                                                c.lineBytes);
                if (p.bytesUsed < f.mapped.size())
                    assert(__asan_address_is_poisoned(f.mapped.data() + p.bytesUsed));
            } else {
                ASAN_POISON_MEMORY_REGION(f.mapped.data(), f.mapped.size());
            }
        }
#endif
        if (f.stage == 4) {
            // The private SlotOwnerOps::copy ran between the two samples.
            const auto &c = f.b.publication.before.page;
            for (size_t y = 0; y < c.height; ++y) {
                const auto *src = f.b.bytes.data() + y * c.stride;
                const auto *dst = f.scratch.data() + 1 + y * c.stride;
                assert(std::equal(src, src + c.lineBytes, dst));
                assert(std::all_of(dst + c.lineBytes, dst + c.stride, [](Byte x) { return !x; }));
            }
            ++f.copies;
            ++f.stage;
            if (f.fault == Fault::SleepAfterCopy) f.route.setAwake(false);
        }
        out = f.stage++ == 3 ? f.b.publication.before : f.b.publication.after;
        if (f.fault == Fault::Changed && f.stage == 6) ++out.page.crc;
        if (f.fault == Fault::Revoke) out.access.authorized = false;
        if (f.fault == Fault::Dark) out.access.ledLit = false;
        return true;
    }
    SessionSample finish(RdiSubmission s, RdiResult result = RdiResult::Success) {
        return buffer.complete(s, result, 0, 1, b.publication.before.page,
                               {3, 0, s.sourceBytes()}, *b.target);
    }
    RdiPlane plane(bool rear = false) const {
        return {rear ? Sensor::Ov13b10 : Sensor::Hi846, RawPacking::Csi2Raw10, rear,
                rear ? 2104u : 1632u, rear ? 1560u : 1224u, rear ? 2640u : 2048u,
                3, mapped.data(), mapped.size()};
    }
    RdiSubmission queue(unsigned slot, size_t offset, bool compact = false) {
        stage = 0;
        auto p = plane(b.access.camera == kRear);
        if (compact) p.stride = p.width / 4 * 5;
        const auto s = buffer.reserve(route.id(), slot, p);
        assert(s.ticket().generation && s.sourceBytes() == p.stride * p.height);
        assert(offset <= p.length - s.sourceBytes());
        assert(!buffer.reserve(route.id(), slot ^ 1, plane()).ticket().generation);
        b.frame(slot);
        b.publication.receipt = nullptr;
        const auto &c = b.publication.before.page;
        for (size_t y = 0; y < p.height; ++y)
            std::copy_n(b.bytes.data() + y * c.stride, p.stride, mapped.data() + offset + y * p.stride);
        return s;
    }
    void closed() const {
        assert(!route.id() && !b.lit && !b.owned && !held);
    }
};

void replay() {
    Replay f;
    RdiSubmission stale{};
    for (bool rear : {false, true}) {
        const auto id = f.route.start(f.hud, rear ? Position::Rear : Position::Front);
        assert(id);
        const auto p = f.plane(rear);
        Planes out(p.width, p.height), reference(p.width, p.height);
        f.b.target = &out.buffer;
        for (unsigned slot : {0u, 1u}) {
            const size_t offset = slot ? 37 : 0;
            const auto s = f.queue(slot, offset);
            const auto &page = f.b.publication.before.page;
            const auto finish = [&](RdiSubmission submitted) {
                return f.buffer.complete(submitted, RdiResult::Success, slot ? 32u : 0u,
                                         slot ? 0u : 1u, page,
                                         {3, offset, offset + s.ticket().bytes}, out.buffer);
            };
            assert(finish(stale) == SessionSample::Drop && !f.stage && f.route.id() == id);
            assert(finish(s) == (slot ? SessionSample::Next : SessionSample::First));
            assert(!f.held && f.releases == f.copies && f.b.delivered == f.copies);
            assert(f.scratch.front() == 0xd3 && f.scratch[s.ticket().bytes + 1] == 0xd3);
            const Raw10View raw{p.sensor, p.packing, p.bayerOrder, f.b.bytes.data(),
                                f.b.bytes.size(), p.width, p.height, page.lineBytes,
                                p.stride, s.ticket().bytes};
            assert(renderRaw10(raw, reference.buffer, &f.b.applied, rear));
            assert(out.y == reference.y && out.uv == reference.uv);
            assert(finish(s) == SessionSample::Drop && f.route.id() == id);
            stale = s;
        }
        assert(f.route.stop(id));
        f.closed();
    }
    assert(f.b.delivered == 4);
}

void sourceLayouts() {
    // Independent extents for the two published modes. Do not construct
    // these inputs with Replay::queue or derive their length from a ticket.
    struct Layout {
        Sensor sensor;
        uint32_t order, width, height, line, stride;
        size_t allocation, used;
    };
    constexpr Layout cases[] = {
        {Sensor::Hi846,   0, 1632, 1224, 2040, 2040, 2496960, 2496960},
        {Sensor::Hi846,   0, 1632, 1224, 2040, 2048, 2506752, 2506744},
        {Sensor::Ov13b10, 1, 2104, 1560, 2630, 2630, 4102800, 4102800},
        {Sensor::Ov13b10, 1, 2104, 1560, 2630, 2640, 4118400, 4118390},
    };
    Replay f;
    RdiSubmission stale{};
    for (auto p : cases) {
        const bool rear = p.sensor == Sensor::Ov13b10;
        Planes out(p.width, p.height), reference(p.width, p.height);
        f.b.target = &out.buffer;
        for (size_t offset : {0u, 1u, 31u, 4095u}) {
            const auto id = f.route.start(f.hud, rear ? Position::Rear : Position::Front);
            assert(id);
            f.stage = 0;
            f.mapped = Bytes(offset + p.allocation, 0xa7);
            const RdiPlane plane{p.sensor, RawPacking::Csi2Raw10, p.order, p.width, p.height,
                                 p.stride, 7, f.mapped.data(), f.mapped.size()};
            const auto s = f.buffer.reserve(id, 0, plane);
            assert(s.ticket().generation == id && s.sourceBytes() == p.allocation);
            f.b.frame(0);
            f.b.publication.receipt = nullptr;
            const auto &page = f.b.publication.before.page;
            assert(s.ticket().bytes == page.frameBytes && page.bayerOrder == p.order);
            if (p.stride == p.line) assert(f.mapped.size() < s.ticket().bytes);
            for (size_t y = 0; y < p.height; ++y) {
                auto *row = f.b.bytes.data() + y * page.stride;
                row[p.line - 1] = Byte(y + offset); // include every final RAW10 low-bit group
                std::copy_n(row, p.line, f.mapped.data() + offset + y * p.stride);
            }
            f.guarded = {plane.index, offset, offset + p.used};
            f.guardedStride = p.stride;
            const auto original = f.mapped;
#ifdef ASAN_POISON_MEMORY_REGION
            ASAN_POISON_MEMORY_REGION(f.mapped.data(), f.mapped.size());
#endif
            const auto finish = [&](RdiSubmission req) {
                return f.buffer.complete(req, RdiResult::Success, 0, 1, page, f.guarded, out.buffer);
            };
            assert(finish(stale) == SessionSample::Drop && f.stage == 0);
            assert(finish(s) == SessionSample::First && !f.held && f.copies == f.releases);
#ifdef ASAN_POISON_MEMORY_REGION
            ASAN_UNPOISON_MEMORY_REGION(f.mapped.data(), f.mapped.size());
#endif
            assert(f.mapped == original && f.scratch.front() == 0xd3);
            const Raw10View raw{p.sensor, plane.packing, p.order, f.b.bytes.data(), f.b.bytes.size(),
                                p.width, p.height, p.line, page.stride, s.ticket().bytes};
            assert(renderRaw10(raw, reference.buffer, &f.b.applied, rear));
            assert(out.y == reference.y && out.uv == reference.uv);
            assert(f.route.stop(id));
            f.closed();
            stale = s;
        }
    }
    assert(f.b.delivered == 16);
}

void rejectLayouts() {
    for (bool rear : {false, true}) {
        Replay f;
        const auto pos = rear ? Position::Rear : Position::Front;
        const auto p = f.plane(rear);
        const uint32_t line = rear ? 2630 : 2040;
        Planes out(p.width, p.height);
        f.b.target = &out.buffer;
        for (unsigned test = 0; test < 7; ++test) {
            auto bad = p;
            bad.stride = line;
            switch (test) {
            case 0: bad.bayerOrder ^= 1; break;
            case 1: --bad.stride; break;
            case 2: ++bad.stride; break;
            case 3: bad.stride = UINT32_MAX; break;
            case 4: bad.length = size_t(line) * p.height - 1; break;
            case 5: // An active-only payload still needs a full DMA allocation.
                bad.stride = p.stride;
                bad.length = size_t(p.stride) * (p.height - 1) + line;
                break;
            case 6: // camtest's requested size before sensor negotiation.
                bad.width = 1280; bad.height = 720; bad.stride = 1600;
                break;
            }
            const auto id = f.route.start(f.hud, pos);
            assert(id && !f.buffer.reserve(id, 0, bad).ticket().generation);
            f.closed();
        }
        const auto *identity = identityFor(p.sensor);
        assert(identity);
        for (size_t i = 0; i < identity->mode_count; ++i) {
            const auto &mode = identity->modes[i];
            if (mode.width == p.width && mode.height == p.height) continue;
            auto other = p;
            other.width = mode.width;
            other.height = mode.height;
            other.stride = mode.width / 4 * 5;
            const auto id = f.route.start(f.hud, pos);
            assert(id && !f.buffer.reserve(id, 0, other).ticket().generation);
            f.closed();
        }
        for (unsigned test = 0; test < 8; ++test) {
            assert(f.route.start(f.hud, pos));
            const bool compact = test >= 2 && test != 7;
            const auto s = f.queue(0, 19, compact);
            auto page = f.b.publication.before.page;
            const size_t end = 19 + s.sourceBytes() - (compact ? 0 : p.stride - line);
            RdiPayload payload{p.index, 19, end};
            switch (test) {
            case 0: case 2: --payload.bytesUsed; break;
            case 1: case 3: ++payload.bytesUsed; break;
            case 4: payload.bytesUsed = 19 + s.ticket().bytes; break;
            case 5: page.stride = line; page.frameBytes = line * p.height; break;
            case 6: page.bayerOrder ^= 1; break;
            case 7: // The last pixel fits at this offset, the reserved DMA extent does not.
                payload.dataOffset = f.mapped.size() - s.sourceBytes() + 1;
                payload.bytesUsed = payload.dataOffset + s.sourceBytes() - (p.stride - line);
                break;
            }
            assert(f.buffer.complete(s, RdiResult::Success, 32, 0, page, payload, out.buffer)
                   == SessionSample::Drop);
            f.closed();
            assert(!f.copies && !f.releases && !f.b.delivered);
        }
        assert(std::all_of(f.scratch.begin(), f.scratch.end(), [](Byte x) { return x == 0xd3; }));
    }
}

void rejectBeforeArm() {
    Replay f;
    auto reject = [&](RdiPlane p) {
        const auto id = f.route.start(f.hud, Position::Front);
        assert(id && !f.buffer.reserve(id, 0, p).ticket().generation);
        f.closed();
    };
    auto p = f.plane();
    p.packing = RawPacking::Unknown; reject(p);
    p = f.plane(); p.sensor = Sensor::S5k4h7; reject(p);
    p = f.plane(); p.bayerOrder = 1; reject(p);
    p = f.plane(); p.width *= 2; reject(p);
    p = f.plane(); p.stride -= 9; reject(p);
    p = f.plane(); p.length = p.stride * p.height - 1; reject(p);
    p = f.plane(); p.base = nullptr; reject(p);
    p = f.plane(); p.length = SIZE_MAX; reject(p);
    p = f.plane(); p.base = f.scratch.data(); p.length = kSlotBytes; reject(p);
    reject(f.plane(true));
    Replay small(2048 * 1224 - 1);
    const auto id = small.route.start(small.hud, Position::Front);
    assert(id && !small.buffer.reserve(id, 0, small.plane()).ticket().generation);
    small.closed();
    assert(!f.copies && !f.b.delivered);
}

void missingEvidence() {
    Replay f;
    const CameraBackend backend{&f.b, Backend::call, Backend::deliver, Backend::arm};
    for (unsigned test = 0; test < 4; ++test) {
        SlotOwnerOps ops{&f, Replay::fact, Replay::confirm, Replay::sample, nullptr};
        if (test == 0) ops.route = nullptr;
        if (test == 1) ops.confirm = nullptr;
        if (test == 2) ops.sample = nullptr;
        if (test == 3)
            ops.copy = [](void *, const SlotTicket &) -> RawCopy { assert(false); return {}; };
        CameraRdiBuffer invalid{backend, ops, f.scratch.data(), f.scratch.size()};
        invalid.route.setConnected(true);
        invalid.route.setAwake(true);
        assert(!invalid.route.start(f.hud, Position::Front));
        assert(!invalid.route.lastId() && !f.b.armed && !f.b.stopped && !f.b.owned && !f.b.lit);
    }
}

// Even two live routes with identical ticket fields must not exchange buffers.
void foreignCallback() {
    Replay a, b;
    Planes out(1632, 1224);
    b.b.target = &out.buffer;
    const auto id = a.route.start(a.hud, Position::Front);
    assert(id && b.route.start(b.hud, Position::Front) == id);
    const auto other = a.queue(0, 0);
    const auto own = b.queue(0, 0);
    auto finish = [&](RdiSubmission s) {
        return b.buffer.complete(s, RdiResult::Success, 0, 1, b.b.publication.before.page,
                                 {3, 0, s.ticket().bytes}, out.buffer);
    };
    assert(finish(other) == SessionSample::Drop && !b.stage && b.route.id() == id);
    assert(finish(own) == SessionSample::First && b.b.delivered == 1);
    assert(a.route.stop(id) && b.route.stop(id));
    a.closed();
    b.closed();
}

void rejectCompletion() {
    Replay f;
    Planes out(1632, 1224);
    f.b.target = &out.buffer;
    for (unsigned test = 0; test < 12; ++test) {
        assert(f.route.start(f.hud, Position::Front));
        const auto s = f.queue(0, 37);
        RdiPayload payload{3, 37, 37 + s.ticket().bytes};
        auto target = out.buffer;
        auto result = RdiResult::Success;
        uint32_t bus1 = 1;
        switch (test) {
        case 0: payload.index = s.ticket().slot; break;
        case 1: --payload.bytesUsed; break;
        case 2: ++payload.bytesUsed; break;
        case 3: payload.dataOffset = SIZE_MAX; break;
        case 4: payload.bytesUsed = SIZE_MAX; break;
        case 5:
            payload.dataOffset = f.mapped.size();
            payload.bytesUsed = payload.dataOffset + s.ticket().bytes;
            break;
        case 6: target.y.data = f.mapped.data(); break;
        case 7: target.uv.data = f.scratch.data(); break;
        case 8: result = RdiResult::Cancelled; break;
        case 9: result = RdiResult::Unknown; break;
        case 10: bus1 = 0; break;
        case 11: ++f.b.publication.before.page.frameSeq; break;
        }
        assert(f.buffer.complete(s, result, 0, bus1, f.b.publication.before.page, payload, target)
               == SessionSample::Drop);
        f.closed();
        assert(!f.copies && !f.releases && !f.b.delivered);
    }
    assert(std::all_of(f.scratch.begin(), f.scratch.end(), [](Byte x) { return x == 0xd3; }));
}

void ownerEvidence(bool compact) {
    for (auto fault : {Fault::Dma, Fault::Sync, Fault::Hold, Fault::Revoke, Fault::Dark,
                       Fault::Changed, Fault::Interlock, Fault::Release}) {
        Replay f;
        f.fault = fault;
        Planes out(1632, 1224);
        f.b.target = &out.buffer;
        assert(f.route.start(f.hud, Position::Front));
        const auto s = f.queue(0, 0, compact);
        const auto status = f.buffer.complete(s, RdiResult::Success, 32, 0,
                                              f.b.publication.before.page,
                                              {3, 0, s.sourceBytes()}, out.buffer);
        f.closed();
        assert(status == (fault == Fault::Release ? SessionSample::First : SessionSample::Drop));
        assert(f.b.delivered == unsigned(fault == Fault::Release));
        assert(f.copies == unsigned(fault >= Fault::Changed));
        assert(f.releases == unsigned(fault >= Fault::Revoke));
    }
}

void reuseAndSwitch() {
    Replay f;
    Planes out(1632, 1224);
    f.b.target = &out.buffer;
    const auto front = f.route.start(f.hud, Position::Front);
    const auto abandoned = f.buffer.reserve(front, 0, f.plane());
    assert(abandoned.ticket().generation && f.route.stop(front));
    const auto rear = f.route.start(f.hud, Position::Rear);
    const auto abandonedRear = f.buffer.reserve(rear, 0, f.plane(true));
    assert(abandonedRear.ticket().generation && f.route.stop(rear));
    const auto back = f.route.start(f.hud, Position::Front);
    const auto first = f.queue(0, 0);
    // No publication between switches. The front ticket reuses sequence,
    // slot, plane address, index, size and camera. Replay current metadata.
    assert(first.ticket().sequence == abandoned.ticket().sequence);
    assert(f.finish(abandoned) == SessionSample::Drop);
    assert(f.finish(abandonedRear, RdiResult::Cancelled) == SessionSample::Drop);
    assert(!f.stage && !f.copies && f.route.id() == back);
    assert(f.finish(first) == SessionSample::First);
    assert(f.finish(f.queue(1, 0)) == SessionSample::Next);
    const auto reuse = f.queue(0, 0);
    assert(first.ticket().generation == reuse.ticket().generation);
    assert(first.ticket().slot == reuse.ticket().slot);
    assert(first.ticket().sequence + 2 == reuse.ticket().sequence);
    f.scratch[1] = 0xee;
    assert(f.finish(first) == SessionSample::Drop);
    assert(f.finish(first, RdiResult::Failed) == SessionSample::Drop);
    assert(f.route.id() == back && !f.stage && f.copies == 2 && f.scratch[1] == 0xee);
    assert(f.finish(reuse) == SessionSample::Next && f.b.delivered == 3);
    assert(f.route.stop(back));
    f.closed();
}

void sequenceLimits() {
    Planes out(1632, 1224);
    for (bool truncated : {false, true}) {
        Replay f;
        f.b.target = &out.buffer;
        f.b.sequence = UINT32_MAX - 1;
        const auto id = f.route.start(f.hud, Position::Front);
        assert(id && f.finish(f.queue(0, 0)) == SessionSample::First);
        const auto s = f.queue(1, 0);
        assert(s.ticket().sequence == uint64_t(UINT32_MAX) + 1);
        if (truncated) {
            // A wrapping 32-bit DQBUF sequence cannot replace GCAM frameSeq.
            f.b.publication.before.page.frameSeq = 0;
            assert(f.finish(s) == SessionSample::Drop && f.copies == 1 && f.b.delivered == 1);
        } else {
            assert(f.finish(s) == SessionSample::Next && f.b.delivered == 2);
            assert(f.route.stop(id));
        }
        f.closed();
    }
    Replay f;
    f.b.target = &out.buffer;
    f.b.sequence = UINT64_MAX - 1;
    const auto id = f.route.start(f.hud, Position::Front);
    const auto last = f.queue(0, 0);
    assert(last.ticket().sequence == UINT64_MAX && f.finish(last) == SessionSample::First);
    f.closed();
    assert(!f.buffer.reserve(id, 1, f.plane()).ticket().generation);
    assert(f.finish(last) == SessionSample::Drop && f.b.delivered == 1);
    assert(!f.route.start(f.hud, Position::Rear));
    f.b.sequence = 0;
    assert(!f.route.start(f.hud, Position::Front));
    f.closed();
}

void switchWhileHeld() {
    // Cancel under Hold with a pending drain. Reuse the same mapping, queue
    // index and slot on the other lens, replaying the new page with old keys.
    for (bool rear : {false, true}) {
        Replay f;
        Planes front(1632, 1224), back(2104, 1560);
        f.b.target = rear ? &back.buffer : &front.buffer;
        const auto next = rear ? Position::Front : Position::Rear;
        const auto id = f.route.start(f.hud, rear ? Position::Rear : Position::Front);
        assert(id);
        const auto old = f.queue(0, 1, true);
        f.fault = Fault::SleepAtHold;
        f.b.draining = true;
        assert(f.buffer.complete(old, RdiResult::Success, 32, 0, f.b.publication.before.page,
                                 {3, 1, 1 + old.sourceBytes()}, *f.b.target) == SessionSample::Drop);
        assert(f.route.id() == id && !f.held && f.releases == 1 && !f.copies && !f.b.delivered);
        f.route.setAwake(true);
        assert(!f.route.start(f.hud, next) && !f.route.stop(id));
        assert(f.finish(old) == SessionSample::Drop && f.b.owned && f.b.lit);
        f.b.draining = false;
        assert(f.route.stop(id));
        f.closed();

        f.fault = Fault::None;
        auto &out = rear ? front : back;
        f.b.target = &out.buffer;
        const auto live = f.route.start(f.hud, next);
        assert(live > id && !f.route.stop(id));
        const auto current = f.queue(0, 31);
        const auto &page = f.b.publication.before.page;
        const RdiPayload payload{3, 31, 31 + current.sourceBytes() - (page.stride - page.lineBytes)};
        const auto y = out.y, uv = out.uv;
        for (auto result : {RdiResult::Success, RdiResult::Cancelled, RdiResult::Failed}) {
            assert(f.buffer.complete(old, result, 0, 1, page, payload, out.buffer)
                   == SessionSample::Drop);
            assert(!f.stage && f.route.id() == live && f.releases == 1 && !f.copies && !f.b.delivered);
            assert(out.y == y && out.uv == uv);
        }
        assert(f.buffer.complete(current, RdiResult::Success, 0, 1, page, payload, out.buffer)
               == SessionSample::First);
        assert(f.copies == 1 && f.b.delivered == 1 && f.releases == 2 && !f.held);
        assert(f.route.stop(live));
        f.closed();
    }
}

void revokeDuringCompletion() {
    Planes out(1632, 1224);
    for (auto fault : {Fault::SleepAtSync, Fault::SleepAtHold, Fault::SleepAfterCopy,
                       Fault::SleepAtRelease}) {
        Replay f;
        f.fault = fault;
        f.b.target = &out.buffer;
        assert(f.route.start(f.hud, Position::Front));
        f.cancel = f.queue(0, 0);
        const auto status = f.finish(f.cancel);
        f.closed();
        const bool committed = fault == Fault::SleepAtRelease;
        assert(status == (committed ? SessionSample::First : SessionSample::Drop));
        assert(f.copies == unsigned(fault == Fault::SleepAfterCopy || committed));
        assert(f.releases == unsigned(fault != Fault::SleepAtSync));
        assert(f.b.delivered == unsigned(committed) && f.late == 2);
        assert(f.finish(f.cancel) == SessionSample::Drop);
        assert(!f.route.start(f.hud, Position::Front));
    }
    Replay f;
    f.b.target = &out.buffer;
    const auto id = f.route.start(f.hud, Position::Front);
    f.cancel = f.queue(0, 0);
    f.b.draining = true;
    f.route.setAwake(false);
    assert(f.route.id() == id && f.b.owned && f.b.lit && f.late == 1);
    assert(f.finish(f.cancel) == SessionSample::Drop && !f.stage);
    f.b.draining = false;
    assert(f.route.stop(id) && f.late == 2 && !f.copies && !f.b.delivered);
    f.closed();
    f.route.setAwake(true);
    assert(f.route.start(f.hud, Position::Front) > id);
    const auto live = f.queue(0, 0);
    assert(f.finish(f.cancel) == SessionSample::Drop && !f.stage);
    assert(f.finish(live) == SessionSample::First && f.b.delivered == 1);
    f.cancel = {};
    assert(f.route.stop(f.route.id()));
    f.closed();
}
} // namespace

int main() {
    replay();
    sourceLayouts();
    rejectLayouts();
    rejectBeforeArm();
    missingEvidence();
    foreignCallback();
    rejectCompletion();
    ownerEvidence(false);
    ownerEvidence(true);
    reuseAndSwitch();
    sequenceLimits();
    switchWhileHeld();
    revokeDuringCompletion();
    std::puts("RDI buffer: 16 source layouts, sensor mode exclusions and held lens switches passed");
    std::puts("RDI buffer: compact RAW10, last active byte, canonical padding and Bayer checks passed");
    std::puts("RDI buffer: slot reuse, lens switches, sequence limits and power revocation passed");
    std::puts("RDI buffer: front/rear RAW10, offsets, stale events and independent owner checks passed");
}
