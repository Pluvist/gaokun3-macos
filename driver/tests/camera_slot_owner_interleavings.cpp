// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "Camera/CameraSlotOwner.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

using namespace gkcam::slots;

// Synthetic, independently recorded events. Never infer readiness from page.
static constexpr uint32_t extent = 2048 * 1224;
static uint8_t source[2][extent], isolated[extent];
static constexpr SlotBoundary initial{{21, 71, kFront, true, true, true}, 100, 1000};

struct Record {
    SlotTicket key{};
    Sample snapshot{};
    bool dma = false, visible = false, pinned = false;
    unsigned holds = 0, samples = 0, copies = 0, attempts = 0, returns = 0, checks = 0;
};

enum class Cancel { Never, Copy, BeforeCheck, AfterCheck, AfterCommit, Release };

struct Rig {
    CameraSlots gate;
    CameraSlotOwner owner{{this, route, confirm, sample, copy}};
    SlotBoundary boundary{};
    Record log[8]{};
    unsigned count = 0, commits = 0, checks = 0, quiet = 0, drains = 0;
    uint64_t clock = 0;
    Cancel cancel = Cancel::Never;
    bool releasePending = false, lostAck = false, drainPending = false, trace = false;
    Record *active = nullptr;
    Result expected{}, actual{};

    Record &lookup(const SlotTicket &t) {
        for (unsigned i = 0; i < count; ++i) {
            auto &r = log[i];
            const auto &k = r.key;
            if (t.generation == k.generation && t.sequence == k.sequence) {
                assert(t.lease == k.lease && t.slot == k.slot && t.camera == k.camera && t.bytes == k.bytes);
                return r;
            }
        }
        assert(false);
        return log[0];
    }

    void stop() {
        gate.stop(boundary.access.generation);
        owner.stop(boundary.access.generation);
    }

    void reenter(Cancel point) {
        if (cancel != point) return;
        cancel = Cancel::Never;
        assert(active && active->pinned);
        const auto id = owner.id();
        // A nested producer cannot consume either slot, even before revocation.
        for (unsigned i = 0; i < count; ++i) {
            const auto &t = log[i].key;
            assert(!owner.take(t, sink, this) && !owner.discard(t));
            assert(!owner.dmaComplete(t) && !owner.cpuSynchronized(t));
        }
        stop();
        assert(!owner.live() && owner.id() == id);
        assert(!owner.reserve(id, 0).generation && !owner.reserve(id, 1).generation);
        assert(!owner.drain(id) && !owner.begin({{id + 1, 77, kFront, true, true, true}, 102, 9000}));
    }

    static bool route(void *ctx, const SlotBoundary &b, RouteFact fact) {
        auto &r = *static_cast<Rig *>(ctx);
        assert(r.boundary.access.generation == b.access.generation);
        if (fact == RouteFact::Started) return true;
        assert(!r.owner.live() && !r.owner.drain(b.access.generation));
        if (fact == RouteFact::Quiesced) {
            ++r.quiet;
            r.stop(); // Synchronous cancellation notification while quiescing.
            return true;
        }
        ++r.drains;
        if (r.drainPending) return false;
        for (auto &frame : r.log) {
            if (!frame.pinned) continue;
            assert(frame.attempts == 1 && !frame.returns && r.releasePending);
            ++frame.returns; // External acknowledgement of the original release.
            frame.pinned = false;
        }
        return true;
    }

    static bool confirm(void *ctx, const SlotTicket &t, SlotFact fact) {
        auto &r = *static_cast<Rig *>(ctx);
        auto &f = r.lookup(t);
        if (fact == SlotFact::DmaComplete) return f.dma;
        if (fact == SlotFact::CpuSynchronized) return f.dma && f.visible;
        assert(r.active == &f && f.dma && f.visible);
        if (fact == SlotFact::Hold) {
            assert(!f.pinned && !f.holds);
            ++f.holds;
            f.pinned = true;
            return true;
        }
        assert(f.pinned);
        if (fact == SlotFact::Interlocked) return f.samples == 2 && f.copies == 1;
        assert(!f.attempts && !f.returns);
        ++f.attempts;
        r.reenter(Cancel::Release);
        if (r.releasePending && !r.lostAck) return false;
        ++f.returns;
        f.pinned = false;
        return !r.lostAck;
    }

    static bool sample(void *ctx, const SlotTicket &t, Sample &s) {
        auto &r = *static_cast<Rig *>(ctx);
        auto &f = r.lookup(t);
        assert(f.pinned && f.samples == f.copies && f.samples < 2);
        ++f.samples;
        s = f.snapshot;
        s.observedNs = ++r.clock;
        return true;
    }

    static RawCopy copy(void *ctx, const SlotTicket &t) {
        auto &r = *static_cast<Rig *>(ctx);
        auto &f = r.lookup(t);
        assert(f.pinned && f.samples == 1 && !f.copies);
        ++f.copies;
        memcpy(isolated, source[t.slot], extent);
        r.reenter(Cancel::Copy);
        return {isolated, extent};
    }

    static bool sink(void *ctx, const Sample &a, const Sample &b, RawCopy data, const Receipt &proof) {
        auto &r = *static_cast<Rig *>(ctx);
        auto &f = *r.active;
        assert(f.pinned && !f.checks && f.copies == 1 && f.samples == 2);
        assert(proof.generation == f.key.generation && proof.lease == f.key.lease);
        assert(samePublication(proof.published, f.snapshot.page));
        assert(proof.destination.data == isolated && data.data == isolated && data.bytes == extent);
        assert(isolated[0] == uint8_t(f.key.sequence) && isolated[extent - 1] == uint8_t(f.key.generation));
        assert(proof.heldThroughCopy && proof.dmaComplete && proof.cpuSynchronized && proof.interlocked);
        r.reenter(Cancel::BeforeCheck);
        const auto result = r.gate.check(a, b, data, &proof);
        r.actual = result;
        ++f.checks;
        ++r.checks;
        assert(result.status == r.expected.status && result.missed == r.expected.missed);
        r.reenter(Cancel::AfterCheck);
        if (result.status != Status::Accepted || !r.owner.live()) return false;
        ++r.commits;
        r.reenter(Cancel::AfterCommit);
        return true;
    }

    void begin(SlotBoundary b = initial) {
        boundary = b;
        owner.setConnected(true);
        assert(owner.begin(b) && gate.begin(b.access, b.priorSeq, b.startNs));
        clock = b.startNs + 100;
    }

    Record &reserve(uint32_t slot, uint64_t seq) {
        assert(count < 8);
        auto &f = log[count++];
        f.key = owner.reserve(boundary.access.generation, slot);
        assert(f.key.generation == boundary.access.generation && f.key.sequence == seq);
        assert(f.key.slot == slot && f.key.bytes == extent);
        const auto stamp = boundary.startNs + seq - boundary.priorSeq;
        f.snapshot = {boundary.access, clock,
                      {kMagic, kVersion, kFront, kFront, kFront, 1632, 1224, 2040, 2048,
                       extent, 0, 0, 0, seq, stamp, slot, 0, 0, 0, 0, 0, 0, 0}};
        source[slot][0] = uint8_t(seq);
        source[slot][extent - 1] = uint8_t(f.key.generation);
        return f;
    }

    void dma(Record &f) {
        f.dma = true;
        assert(owner.dmaComplete(f.key));
    }
    void sync(Record &f) {
        f.visible = true;
        assert(owner.cpuSynchronized(f.key));
    }
    void publish(Record &f) { assert(owner.publish(f.key, f.snapshot.page)); }
    void ready(Record &f) { dma(f); sync(f); publish(f); }

    void take(Record &f, Result wanted, bool commit = true) {
        active = &f;
        expected = wanted;
        const auto prior = commits;
        assert(owner.take(f.key, sink, this) == commit && commits == prior + unsigned(commit));
        assert(f.checks == 1 && f.holds == 1 && f.attempts == 1);
        assert(f.returns == unsigned(!releasePending || lostAck));
        if (trace) {
            const char *status = actual.status == Status::Accepted ? "Accepted" :
                                 actual.status == Status::Sequence ? "Sequence" : "Closed";
            printf("gen %u frame %u slot %u: %s missed=%u committed=%u returned=%u\n",
                   unsigned(f.key.generation), unsigned(f.key.sequence), f.key.slot,
                   status, unsigned(actual.missed), commits - prior, f.returns);
        }
        assert(!owner.take(f.key, sink, this) && !owner.discard(f.key));
        active = nullptr;
    }

    void noProof(const Record &f, Status wanted) {
        // Even a correctly shaped private destination and identical samples
        // cannot stand in for the missing producer receipt.
        actual = gate.check(f.snapshot, f.snapshot, {isolated, extent}, nullptr);
        assert(actual.status == wanted && actual.missed == 0);
    }

    void finish() {
        stop();
        assert(owner.drain(boundary.access.generation));
        assert(!owner.drain(boundary.access.generation) && !owner.id());
        for (const auto &f : log)
            assert(!f.pinned && f.attempts == f.holds && f.returns == f.holds && f.holds <= 1);
    }
};

// Both slots are reserved. Each lane has DMA, sync, publish, take. Enumerate
// every merge preserving per-lane order and publication 101 before 102.
static void interleave() {
    unsigned schedules = 0, reversed = 0;
    for (unsigned mask = 0; mask < 256; ++mask) {
        unsigned step[2]{};
        bool legal = true;
        for (unsigned i = 0; i < 8; ++i) {
            const unsigned lane = (mask >> i) & 1;
            if (++step[lane] > 4 || (step[1] >= 3 && step[0] < 3)) legal = false;
        }
        if (!legal) continue;
        ++schedules;
        Rig r;
        r.begin();
        r.trace = mask == 0xf0;
        Record *frames[] = {&r.reserve(0, 101), &r.reserve(1, 102)};
        step[0] = step[1] = 0;
        for (unsigned i = 0; i < 8; ++i) {
            const unsigned lane = (mask >> i) & 1;
            auto &f = *frames[lane];
            switch (++step[lane]) {
            case 1: r.dma(f); break;
            case 2: r.sync(f); break;
            case 3: r.publish(f); break;
            case 4:
                if (lane && step[0] < 4) {
                    ++reversed;
                    r.trace = reversed == 1;
                    r.take(f, {Status::Accepted, 1});
                    assert(!r.owner.reserve(21, 0).generation);
                } else if (!lane && step[1] == 4) {
                    r.take(f, {Status::Sequence, 0}, false);
                } else r.take(f, {Status::Accepted, 0});
                break;
            }
        }
        auto &next = r.reserve(0, 103);
        assert(!r.owner.dmaComplete(frames[0]->key));
        r.ready(next);
        r.take(next, {Status::Accepted, 0});
        assert(r.checks == 3);
        r.finish();
    }
    assert(schedules == 35 && reversed == 10);
    printf("two slots: %u schedules, %u reversed, %u per-frame checks passed\n",
           schedules, reversed, schedules * 3);
}

static void missingSync() {
    Rig r;
    r.begin();
    auto &a = r.reserve(0, 101);
    auto &b = r.reserve(1, 102);
    assert(!r.owner.dmaComplete(a.key) && !r.owner.cpuSynchronized(a.key));
    r.dma(a);
    r.dma(b);
    r.sync(b);
    for (int i = 0; i < 2; ++i) {
        assert(!r.owner.cpuSynchronized(a.key) && !r.owner.publish(a.key, a.snapshot.page));
        assert(!r.owner.publish(b.key, b.snapshot.page) && !r.owner.take(a.key, r.sink, &r));
        assert(!r.owner.discard(a.key) && !r.owner.reserve(21, 0).generation && !a.holds);
        r.noProof(a, Status::Unconfirmed);
    }
    r.sync(a);
    r.publish(a);
    r.take(a, {Status::Accepted, 0});
    auto &c = r.reserve(0, 103);
    r.dma(c);
    assert(!r.owner.cpuSynchronized(a.key) && !r.owner.cpuSynchronized(c.key));
    r.sync(c);
    assert(!r.owner.publish(c.key, c.snapshot.page));
    r.publish(b);
    r.publish(c);
    assert(r.owner.discard(c.key) && !r.owner.discard(c.key) && !c.holds);
    r.take(b, {Status::Accepted, 0});
    auto &d = r.reserve(1, 104);
    r.ready(d);
    r.take(d, {Status::Accepted, 1});
    assert(r.checks == 3 && r.commits == 3);
    r.finish();
}

static void sleepAndReplay() {
    Rig r;
    r.begin();
    auto &a = r.reserve(0, 101);
    r.ready(a);
    r.take(a, {Status::Accepted, 0});
    r.finish();
    r.noProof(a, Status::Closed);
    auto wake = initial;
    ++wake.access.generation;
    wake.startNs = 2000;
    assert(!r.owner.begin(wake) && !r.gate.begin(wake.access, wake.priorSeq, wake.startNs));
    wake.priorSeq = 101;
    r.begin(wake);
    auto &old = r.reserve(0, 102);
    r.dma(old);
    r.finish(); // Interrupted before sync or publication, no global sequence increment.
    ++wake.access.generation;
    wake.startNs = 3000;
    r.begin(wake);
    auto &fresh = r.reserve(0, 102);
    assert(old.key.lease == fresh.key.lease && old.key.slot == fresh.key.slot);
    assert(old.key.sequence == fresh.key.sequence && old.key.generation != fresh.key.generation);
    r.noProof(old, Status::WrongGeneration);
    r.owner.stop(old.key.generation);
    r.gate.stop(old.key.generation);
    assert(!r.owner.dmaComplete(old.key) && !r.owner.drain(old.key.generation));
    r.dma(fresh);
    assert(!r.owner.cpuSynchronized(old.key));
    r.sync(fresh);
    assert(!r.owner.publish(old.key, old.snapshot.page));
    r.publish(fresh);
    assert(!r.owner.discard(old.key) && !r.owner.take(old.key, r.sink, &r));
    r.take(fresh, {Status::Accepted, 0});
    r.finish();
    ++wake.access.generation;
    wake.startNs = 4000;
    wake.priorSeq = 102;
    r.begin(wake);
    auto &rolled = r.reserve(0, 103);
    r.dma(rolled);
    r.sync(rolled);
    rolled.snapshot.page.frameSeq = 102; // Previous published sequence repeated after wake.
    assert(!r.owner.publish(rolled.key, rolled.snapshot.page) && !r.owner.live());
    assert(!r.owner.take(rolled.key, r.sink, &r) && !rolled.holds && r.commits == 2);
    r.finish();
    // A published and discarded frame still advances the producer watermark.
    ++wake.access.generation;
    wake.startNs = 5000;
    r.begin(wake);
    auto &discarded = r.reserve(0, 103);
    r.ready(discarded);
    assert(r.owner.discard(discarded.key));
    r.finish();
    ++wake.access.generation;
    wake.startNs = 6000;
    assert(!r.owner.begin(wake)); // Consumer cursor is still 102.
    wake.priorSeq = 103;
    r.begin(wake);
    auto &resumed = r.reserve(0, 104);
    r.ready(resumed);
    r.take(resumed, {Status::Accepted, 0});
    r.finish();
}

static void revokeAndReturn() {
    constexpr Cancel phases[]{Cancel::Copy, Cancel::BeforeCheck, Cancel::AfterCheck,
                              Cancel::AfterCommit, Cancel::Release};
    for (const auto phase : phases) {
        Rig r;
        r.begin();
        auto &a = r.reserve(0, 101);
        auto &b = r.reserve(1, 102);
        r.ready(a);
        r.ready(b);
        r.cancel = phase;
        r.trace = phase == Cancel::AfterCheck || phase == Cancel::AfterCommit;
        if (phase == Cancel::Copy) {
            r.active = &a;
            assert(!r.owner.take(a.key, r.sink, &r) && !r.checks && a.returns == 1);
            r.active = nullptr;
        } else if (phase == Cancel::BeforeCheck) r.take(a, {Status::Closed, 0}, false);
        else r.take(a, {Status::Accepted, 0}, phase != Cancel::AfterCheck);
        assert(r.cancel == Cancel::Never && !r.owner.live() && !b.holds);
        assert(!r.owner.take(b.key, r.sink, &r) && !r.owner.discard(b.key));
        r.noProof(b, Status::Closed);
        r.finish();
    }
    for (unsigned lost = 0; lost <= 1; ++lost) {
        Rig r;
        r.begin();
        auto &a = r.reserve(0, 101);
        r.ready(a);
        r.lostAck = lost != 0;
        r.releasePending = r.drainPending = true;
        r.take(a, {Status::Accepted, 0});
        assert(!r.owner.live() && a.pinned == !lost);
        r.stop();
        assert(!r.owner.drain(21) && !r.owner.drain(21) && r.quiet == 1 && r.drains == 2);
        assert(a.attempts == 1 && a.returns == lost && !r.owner.reserve(21, 1).generation);
        r.drainPending = false;
        r.finish();
        assert(a.attempts == 1 && a.returns == 1 && r.quiet == 1 && r.drains == 3);
    }
}

int main() {
    interleave();
    missingSync();
    sleepAndReplay();
    revokeAndReturn();
    puts("sync isolation, sleep/replay, cancellation and exactly-once return passed");
}
