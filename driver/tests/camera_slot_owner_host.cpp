// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "Camera/CameraSlotOwner.h"

#include <assert.h>
#include <initializer_list>
#include <stdio.h>
#include <string.h>
#include <type_traits>

using namespace gkcam::slots;
static_assert(!std::is_copy_constructible_v<CameraSlotOwner>);
static_assert(!std::is_move_constructible_v<CameraSlotOwner>);

// Deterministic contract inputs only. No mappings, driver calls or devices.
static uint8_t raw[2][kSlotBytes], destination[kSlotBytes];
static constexpr SlotBoundary front{{7, 51, kFront, true, true, true}, 40, 100};
static constexpr SlotBoundary rear{{8, 52, kRear, true, true, true}, 42, 200};

static Control publication(SlotTicket t, uint64_t ns) {
    Control p{};
    const bool back = t.camera == kRear;
    p.magic = kMagic;
    p.version = kVersion;
    p.availMask = kFront | kRear;
    p.state = p.activeCam = t.camera;
    p.width = back ? 2104 : 1632;
    p.height = back ? 1560 : 1224;
    p.lineBytes = p.width / 4 * 5;
    p.stride = (p.lineBytes + 15) & ~15U;
    p.frameBytes = p.stride * p.height;
    p.bayerOrder = p.rotate180 = back;
    p.frameSeq = t.sequence;
    p.frameSlot = t.slot;
    p.frameTimestampNs = ns;
    assert(t.bytes == p.frameBytes);
    return p;
}

enum class Hook {
    None, Start, Dma, Sync, Hold, Before, Copy, After, Interlock, Sink, Release, Quiet, Drain
};
enum class Fault { None, Lease, Denied, Led, Changed, Clock, Empty, Short, Wrap };

struct Fixture {
    SlotBoundary boundary = front;
    CameraSlots gate;
    CameraSlotOwner owner{{this, route, confirm, sample, copy}};
    Hook fail = Hook::None, cancel = Hook::None;
    Fault fault = Fault::None;
    bool disconnect = false, pinned = false;
    unsigned trips = 0, quiet = 0, drains = 0, releases = 0, samples = 0, copies = 0, sinks = 0;
    Control page{};
    Result result{};

    bool event(Hook h) {
        if (h == cancel) {
            ++trips;
            const auto id = owner.id();
            if (disconnect) owner.setConnected(false);
            else owner.stop(id);
            assert(id && !owner.live() && owner.id() == id);
            assert(!owner.drain(id) && !owner.begin(rear) && !owner.reserve(id, 0).generation);
        }
        return h != fail;
    }

    static bool route(void *ctx, const SlotBoundary &b, RouteFact fact) {
        auto &f = *static_cast<Fixture *>(ctx);
        assert(b.access.generation == f.boundary.access.generation);
        assert(b.access.lease == f.boundary.access.lease && b.access.camera == f.boundary.access.camera);
        assert(b.priorSeq == f.boundary.priorSeq && b.startNs == f.boundary.startNs);
        if (fact == RouteFact::Started) return f.event(Hook::Start);
        assert(!f.owner.live());
        if (fact == RouteFact::Quiesced) {
            ++f.quiet;
            return f.event(Hook::Quiet);
        }
        ++f.drains;
        if (!f.event(Hook::Drain)) return false;
        f.pinned = false;
        return true;
    }

    static bool confirm(void *ctx, const SlotTicket &t, SlotFact fact) {
        auto &f = *static_cast<Fixture *>(ctx);
        assert(t.generation == f.boundary.access.generation && t.lease == f.boundary.access.lease);
        assert(t.camera == f.boundary.access.camera && t.slot < 2);
        if (fact == SlotFact::DmaComplete) return f.event(Hook::Dma);
        if (fact == SlotFact::CpuSynchronized) return f.event(Hook::Sync);
        assert(t.sequence == f.page.frameSeq && t.slot == f.page.frameSlot);
        if (fact == SlotFact::Hold) {
            assert(!f.pinned);
            f.samples = 0;
            f.pinned = f.event(Hook::Hold);
            return f.pinned;
        }
        assert(f.pinned);
        if (fact == SlotFact::Interlocked) return f.event(Hook::Interlock);
        ++f.releases;
        if (!f.event(Hook::Release)) return false;
        f.pinned = false;
        return true;
    }

    static bool sample(void *ctx, const SlotTicket &t, Sample &out) {
        auto &f = *static_cast<Fixture *>(ctx);
        assert(f.pinned && f.samples < 2 && t.sequence == f.page.frameSeq);
        ++f.samples;
        out = {f.boundary.access, f.page.frameTimestampNs + f.samples, f.page};
        if (f.fault == Fault::Lease) ++out.access.lease;
        if (f.fault == Fault::Denied) out.access.authorized = false;
        if (f.samples == 2) {
            if (f.fault == Fault::Led) out.access.ledLit = false;
            if (f.fault == Fault::Changed) ++out.page.expLines;
            if (f.fault == Fault::Clock) out.observedNs = f.page.frameTimestampNs;
        }
        return f.event(f.samples == 1 ? Hook::Before : Hook::After);
    }

    static RawCopy copy(void *ctx, const SlotTicket &t) {
        auto &f = *static_cast<Fixture *>(ctx);
        assert(f.pinned && f.samples == 1 && t.bytes == f.page.frameBytes);
        ++f.copies;
        assert(!f.owner.reserve(t.generation, t.slot).generation);
        assert(!f.owner.discard(t) && !f.owner.take(t, sink, ctx));
        if (!f.event(Hook::Copy) || f.fault == Fault::Empty) return {};
        if (f.fault == Fault::Short) return {destination, t.bytes - 1};
        if (f.fault == Fault::Wrap) return {reinterpret_cast<const uint8_t *>(UINTPTR_MAX), t.bytes};
        memcpy(destination, raw[t.slot], t.bytes);
        return {destination, t.bytes};
    }

    static bool sink(void *ctx, const Sample &before, const Sample &after,
                     RawCopy data, const Receipt &proof) {
        auto &f = *static_cast<Fixture *>(ctx);
        assert(f.owner.live() && f.pinned && f.samples == 2 && data.data == destination);
        assert(data.bytes == f.page.frameBytes && !memcmp(data.data, raw[f.page.frameSlot], data.bytes));
        ++f.sinks;
        f.result = f.gate.check(before, after, data, &proof);
        assert(f.result.status == Status::Accepted);
        return f.event(Hook::Sink);
    }

    void start(SlotBoundary b = front) {
        boundary = b;
        owner.setConnected(true);
        assert(owner.begin(b) && owner.live() && owner.id() == b.access.generation);
        assert(gate.begin(b.access, b.priorSeq, b.startNs));
    }

    SlotTicket prepare() {
        const auto t = owner.reserve(owner.id(), 0);
        assert(t.generation && owner.dmaComplete(t) && owner.cpuSynchronized(t));
        page = publication(t, boundary.startNs + 10);
        assert(owner.publish(t, page));
        return t;
    }

    void finish() {
        const auto id = owner.id();
        assert(id);
        gate.stop(id);
        owner.stop(id);
        assert(owner.drain(id) && !owner.id() && !pinned);
    }
};

static void orderedPublication() {
    Fixture f;
    auto &o = f.owner;
    assert(!o.begin(front) && !o.reserve(7, 0).generation);
    f.start();
    assert(!o.begin(rear) && !o.drain(7));
    assert(!o.reserve(6, 0).generation && !o.reserve(7, 1).generation);
    assert(!o.reserve(7, UINT32_MAX).generation);
    const auto a = o.reserve(7, 0), b = o.reserve(7, 1);
    assert(a.sequence == 41 && b.sequence == 42);
    assert(!o.reserve(7, 0).generation && !o.discard(a));
    const auto pa = publication(a, 110), pb = publication(b, 120);
    assert(!o.cpuSynchronized(a) && !o.publish(a, pa) && !o.take(a, f.sink, &f));
    for (int i = 0; i != 6; ++i) {
        auto bad = a;
        if (i == 0) ++bad.generation;
        if (i == 1) ++bad.lease;
        if (i == 2) ++bad.sequence;
        if (i == 3) ++bad.camera;
        if (i == 4) bad.slot = 2;
        if (i == 5) --bad.bytes;
        assert(!o.dmaComplete(bad));
    }
    assert(o.dmaComplete(b) && o.cpuSynchronized(b) && !o.publish(b, pb));
    f.fail = Hook::Dma;
    assert(!o.dmaComplete(a) && !o.cpuSynchronized(a) && !o.publish(a, pa));
    f.fail = Hook::Sync;
    assert(o.dmaComplete(a) && !o.dmaComplete(a) && !o.cpuSynchronized(a));
    assert(!o.publish(a, pa) && !o.reserve(7, 0).generation);
    f.fail = Hook::None;
    assert(o.cpuSynchronized(a) && !o.cpuSynchronized(a) && o.publish(a, pa));
    assert(!o.publish(a, pa) && o.publish(b, pb) && !o.reserve(7, 0).generation);
    assert(o.discard(a) && !o.discard(a));
    const auto c = o.reserve(7, 0);
    assert(c.sequence == 43 && !o.dmaComplete(a) && !o.discard(a));
    assert(!o.reserve(7, 1).generation);
    f.page = pb;
    assert(!o.take(b, nullptr, nullptr) && o.take(b, f.sink, &f));
    assert(f.result.missed == 1 && f.releases == 1 && !o.take(b, f.sink, &f));
    assert(o.dmaComplete(c) && o.cpuSynchronized(c));
    f.page = publication(c, 130);
    assert(o.publish(c, f.page) && o.take(c, f.sink, &f) && !f.result.missed);
    f.finish();
}

static void disconnectAndSwitch() {
    Fixture f;
    f.start();
    auto &o = f.owner;
    const auto old = f.prepare(), pending = o.reserve(7, 1);
    assert(pending.sequence == 42);
    o.setConnected(false);
    f.gate.stop(7);
    assert(!o.live() && !o.take(old, f.sink, &f) && !o.dmaComplete(pending));
    assert(!o.drain(8) && !o.begin(rear));
    f.fail = Hook::Quiet;
    assert(!o.drain(7) && f.quiet == 1 && !f.drains);
    o.setConnected(true);
    f.fail = Hook::Drain;
    assert(!o.drain(7) && f.quiet == 2 && f.drains == 1 && !o.begin(rear));
    o.stop(7);
    f.fail = Hook::None;
    assert(o.drain(7) && f.quiet == 2 && f.drains == 2);
    assert(!o.begin(front));
    auto invalid = rear;
    invalid.priorSeq = 40;
    assert(!o.begin(invalid));
    invalid = rear;
    invalid.startNs = 109;
    assert(!o.begin(invalid));
    f.start(rear);
    o.stop(7);
    assert(o.live() && !o.dmaComplete(pending) && !o.take(old, f.sink, &f));
    const auto t = f.prepare();
    assert(t.slot == 0 && t.sequence == 43 && t.bytes == 4118400);
    assert(o.take(t, f.sink, &f) && f.result.missed == 0);
    f.finish();
}

static void missingEvidence() {
    for (auto h : {Hook::Hold, Hook::Before, Hook::Copy, Hook::After, Hook::Interlock}) {
        Fixture f;
        f.start();
        const auto t = f.prepare();
        f.fail = h;
        assert(!f.owner.take(t, f.sink, &f) && !f.sinks && !f.owner.live());
        assert(f.releases == (h == Hook::Hold ? 0U : 1U));
        f.finish();
    }
    for (auto fault : {Fault::Lease, Fault::Denied, Fault::Led, Fault::Changed, Fault::Clock,
                       Fault::Empty, Fault::Short, Fault::Wrap}) {
        Fixture f;
        f.start();
        const auto t = f.prepare();
        f.fault = fault;
        assert(!f.owner.take(t, f.sink, &f) && !f.sinks && !f.owner.live() && f.releases == 1);
        if (fault == Fault::Lease || fault == Fault::Denied) assert(!f.copies);
        f.finish();
    }
    for (auto h : {Hook::Sink, Hook::Release}) {
        Fixture f;
        f.start();
        const auto t = f.prepare();
        f.fail = h;
        assert(f.owner.take(t, f.sink, &f) == (h == Hook::Release));
        assert(f.owner.live() == (h == Hook::Sink) && f.sinks == 1 && f.releases == 1);
        assert(!f.owner.take(t, f.sink, &f));
        f.finish();
    }
}

static void nestedStop() {
    for (bool unplug : {false, true}) {
        for (auto h : {Hook::Start, Hook::Dma, Hook::Sync, Hook::Hold, Hook::Before, Hook::Copy,
                       Hook::After, Hook::Interlock, Hook::Sink, Hook::Release, Hook::Quiet, Hook::Drain}) {
            Fixture f;
            auto &o = f.owner;
            f.cancel = h;
            f.disconnect = unplug;
            if (h == Hook::Start) {
                o.setConnected(true);
                assert(!o.begin(front));
            } else {
                f.start();
                const auto t = o.reserve(7, 0);
                if (h == Hook::Dma) assert(!o.dmaComplete(t));
                else if (h == Hook::Sync) assert(o.dmaComplete(t) && !o.cpuSynchronized(t));
                else if (h == Hook::Quiet || h == Hook::Drain) o.stop(7);
                else {
                    f.page = publication(t, 110);
                    assert(o.dmaComplete(t) && o.cpuSynchronized(t) && o.publish(t, f.page));
                    const bool committed = h == Hook::Sink || h == Hook::Release;
                    assert(o.take(t, f.sink, &f) == committed);
                    assert(f.sinks == unsigned(committed) && f.releases == 1);
                }
            }
            assert(!o.live() && o.id() == 7 && !o.begin(rear));
            f.finish();
            assert(f.trips == 1 && !o.begin(front));
            if (unplug) assert(!o.begin(rear));
        }
    }
}

static void boundaries() {
    CameraSlotOwner empty({});
    empty.setConnected(true);
    assert(!empty.begin(front));
    Fixture f;
    f.owner.setConnected(true);
    auto b = front;
    b.access.exclusive = false;
    assert(!f.owner.begin(b));
    f.fail = Hook::Start;
    assert(!f.owner.begin(front) && f.owner.id() == 7);
    f.finish();
    assert(!f.owner.begin(front));
    for (int i = 0; i < 7; ++i) {
        Fixture bad;
        bad.start();
        const auto t = bad.owner.reserve(7, 0);
        assert(bad.owner.dmaComplete(t) && bad.owner.cpuSynchronized(t));
        auto p = publication(t, 110);
        if (i == 0) ++p.frameSeq;
        if (i == 1) ++p.frameSlot;
        if (i == 2) p.frameTimestampNs = 100;
        if (i == 3) p.kernelErr = -1;
        if (i == 4) p.state = 4;
        if (i == 5) ++p.stride;
        if (i == 6) p.availMask = kRear;
        assert(!bad.owner.publish(t, p) && !bad.owner.live());
        bad.finish();
    }
    Fixture limit;
    b = front;
    b.access.generation = b.priorSeq = UINT64_MAX;
    limit.owner.setConnected(true);
    assert(!limit.owner.begin(b));
    --b.priorSeq;
    limit.start(b);
    const auto t = limit.prepare();
    assert(t.sequence == UINT64_MAX && !limit.owner.reserve(UINT64_MAX, 1).generation);
    assert(limit.owner.take(t, limit.sink, &limit));
    limit.finish();
    assert(!limit.owner.begin(front));
}

int main() {
    memset(raw[0], 0x35, kSlotBytes);
    memset(raw[1], 0xac, kSlotBytes);
    orderedPublication();
    disconnectAndSwitch();
    missingEvidence();
    nestedStop();
    boundaries();
    puts("camera slot owner: ordering, evidence, reentrancy, drain and boundaries passed");
}
