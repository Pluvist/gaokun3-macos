// SPDX-License-Identifier: BSD-2-Clause-Patent
#define PEN_CHAIN_FIFO
#include "pstream_host.cpp"
#include "GaokunPenGeniLease.h"
#include "pipeline_host.h"

namespace {
// Only synthetic evidence. The inherited FIFO asserts on unpinned I/O.
ThpbGrant grant(uint64_t id) {
    return {id, 12000000, true, true, true, true, true, true};
}
struct Source : Fake {
    GeniLease<Source> lease{*this};
    unsigned fenced = 0, underPin = 0, delivered = 0, takes = 0;
    uint64_t lastFence = 0;
    bool lostDuringTake = false;
    unsigned unpinTime = 0;
    PipelineCheck *check = nullptr;

    Source() { prepare(7); }
    void prepare(uint64_t id) {
        assert(!pinned);
        const auto start = now + 1;
        static_cast<Fake &>(*this) = Fake{};
        live.generation = fifoGeneration = id;
        edge = {id, start + 100, start + 900};
        now = start;
    }
    ThpbRearm ready(uint64_t retired, uint64_t id) const {
        return {retired, id, now, true, true, true, true, true, true};
    }
    Edge takeEdge(uint64_t id) {
        ++takes;
        if (id != live.generation) return {};
        if (lostDuringTake) live.cascadeReady = false;
        return Fake::takeEdge();
    }
    void unpin() {
        Fake::unpin();
        now += unpinTime;
    }
    void quarantine(uint64_t id) {
        assert(id > lastFence);
        lastFence = id;
        ++fenced;
        underPin += pinned;
        if (live.generation == id) {
            live.acquired = false;
            ++drops;
        }
    }
    void consume(Peer p, Read r) {
        assert(!pinned && p.validatedHz(r.generation) == 12000000);
        assert(r.status == Read::Complete && r.irqUs == edge.irqUs);
        assert(r.wire == rx && !memcmp(rx, bytes, wireBytes));
        if (check) assert(check->pipe.frame(p.generation, p, r, {}, now));
        ++delivered;
    }
    Read::Status run(uint64_t id = 7) {
        if (now < edge.irqUs + 10) now = edge.irqUs + 10;
        return lease.service(id, rx, 500);
    }
};

void incomplete() {
    Source s;
    assert(s.run() == Read::NoEdge && !s.takes);
    for (auto field : {&ThpbGrant::exclusiveSp21, &ThpbGrant::powerClockMuxVerified,
                       &ThpbGrant::packedPioVerified, &ThpbGrant::panelCascadeStreaming,
                       &ThpbGrant::fallingGpio39, &ThpbGrant::boundedRecoveryAvailable}) {
        auto g = grant(7);
        g.*field = false;
        assert(!s.lease.admit(g, s.ready(0, 7)));
    }
    assert(!s.lease.admit(grant(7), {}));
    assert(!s.lease.admit(grant(6), s.ready(0, 6)));
    assert(!s.lease.admit(grant(7), s.ready(0, 8)));
    s.prepare(7);
    assert(s.lease.admit(grant(7), s.ready(0, 7)));
    s.edge.deadlineUs = s.edge.irqUs;
    assert(s.run() == Read::Expired && s.fenced == 1 && !s.pins);
    for (unsigned replacement = 0; replacement < 2; ++replacement) {
        const auto id = 7 + replacement;
        s.prepare(id);
        assert(!s.lease.admit(grant(id), {}));
        assert(s.run(id) == Read::NoEdge && !s.commands && !s.pins && s.pending);
    }
    for (auto field : {&ThpbRearm::workDrained, &ThpbRearm::engineIdle,
                       &ThpbRearm::csInactive, &ThpbRearm::fifosEmpty,
                       &ThpbRearm::irqPendingCleared, &ThpbRearm::irqDeasserted}) {
        auto r = s.ready(7, 8);
        r.*field = false;
        assert(!s.lease.admit(grant(8), r));
    }
    assert(!s.lease.admit(grant(8), s.ready(0, 8)));
    assert(!s.lease.admit(grant(8), s.ready(7, 9)));
    assert(s.takes == 1 && !s.accesses);
    s.prepare(8);
    assert(s.lease.admit(grant(8), s.ready(7, 8)));
    s.lease.retire(7);
    assert(s.run(7) == Read::NoEdge && s.pending && s.takes == 1);
    assert(s.run(8) == Read::Complete && s.delivered == 1 && s.fenced == 1);
}

void failures() {
    for (unsigned fault = 0; fault < 7; ++fault) {
        Source s;
        assert(s.lease.admit(grant(7), s.ready(0, 7)));
        switch (fault) {
        case 0: s.contended = 2; break;
        case 1: s.fifoGeneration = 6; break;
        case 2: s.cut = 1; s.valid = 2; break;
        case 3: s.failPoll = 1; s.cancelAck = s.abortAck = false; break;
        case 4: s.onRelease = Fake::Rebound; break;
        case 5: s.onRelease = Fake::TooLate; break;
        case 6: s.pending = false; s.live.cascadeReady = false; break;
        }
        const auto expected = fault == 0 ? Read::Busy :
            fault == 4 || fault == 6 ? Read::PeerUnavailable :
            fault == 5 ? Read::Expired : Read::IoError;
        assert(s.run() == expected);
        assert(s.fenced == 1 && !s.delivered && !s.pinned && s.lastFence == 7);
        assert(s.underPin == unsigned(fault >= 1 && fault <= 3));
        if (fault == 3) assert(s.running && s.cancels == 1 && s.aborts == 1);
        if (fault == 4) assert(s.live.generation == 8 && s.live.acquired);
        const auto count = s.accesses;
        s.pending = s.live.acquired = true;
        assert(!s.lease.admit(grant(7), s.ready(7, 7)));
        assert(s.run() == Read::NoEdge && s.pending && count == s.accesses);
        s.lease.retire(7);
        assert(s.fenced == 1);
    }
}

void lifetime() {
    PipelineCheck check;
    Source s;
    s.check = &check;
    assert(s.lease.admit(grant(7), s.ready(0, 7)));
    check.begin(s.live, s.now);
    const auto premature = s.ready(7, 8);
    s.pending = false;
    s.lostDuringTake = true;
    assert(s.run() == Read::PeerUnavailable && s.fenced == 1 && !s.pins);
    assert(check.pipe.disconnect(s.lastFence) && !check.pipe.active());
    const auto tie = s.ready(7, 8);
    s.lostDuringTake = false;
    s.prepare(8);
    assert(!s.lease.admit(grant(8), premature));
    assert(!s.lease.admit(grant(8), tie));
    auto future = s.ready(7, 8);
    ++future.verifiedUs;
    assert(!s.lease.admit(grant(8), future));
    assert(s.lease.admit(grant(8), s.ready(7, 8)));
    check.begin(s.live, s.now);
    s.edge.generation = 7; // callback was already queued
    assert(s.run(8) == Read::NoEdge && !s.pins && check.pipe.active());
    s.prepare(8);
    s.lease.retire(7);
    assert(s.run(7) == Read::NoEdge && s.pending);
    assert(s.run(8) == Read::Complete && s.delivered == 1 && check.pipe.active());
    s.pending = true; // the exact same edge must not launch another read
    const auto accesses = s.accesses;
    assert(s.run(8) == Read::Expired && s.accesses == accesses && s.commands == 1);
    assert(s.fenced == 2 && s.lastFence == 8 && !s.pinned);
    assert(check.pipe.disconnect(s.lastFence) && !check.pipe.active());
    puts("dequeue loss fenced, premature/tied/future handovers blocked,"
         " stale failure disconnects replacement 0/1, duplicate commands 0/1");
}

void rearmSweep() {
    unsigned runs = 0;
    for (unsigned delay = 1; delay <= 16; ++delay) {
        for (unsigned gap = 1; gap <= 8; ++gap) {
            for (unsigned phase = 0; phase <= delay; ++phase) {
                Source s;
                assert(s.lease.admit(grant(7), s.ready(0, 7)));
                s.fifoGeneration = 6;
                s.unpinTime = delay;
                assert(s.run() == Read::IoError && s.underPin == 1 && !s.accesses);
                const uint64_t next = 7 + gap;
                auto stale = s.ready(7, next);
                stale.verifiedUs -= delay - phase;
                s.prepare(next);
                assert(!s.lease.admit(grant(next), stale));
                assert(s.run(next) == Read::NoEdge && !s.pins && s.pending);
                s.prepare(next);
                assert(s.lease.admit(grant(next), s.ready(7, next)));
                assert(s.run(next) == Read::Complete && s.delivered == 1);
                ++runs;
            }
        }
    }
    printf("unpin sweep: %u early/tied proofs refused, %u fresh controls complete\n",
           runs, runs);
}

void boundaries() {
    Source s;
    s.live.clockHz /= 2;
    assert(!s.lease.admit(grant(7), s.ready(0, 7)));
    s.prepare(7);
    assert(s.lease.admit(grant(7), s.ready(0, 7)));
    s.edge.irqUs = s.edge.deadlineUs = UINT64_MAX;
    assert(s.lease.service(7, s.rx, 500) == Read::Expired && !s.pins);
    s.prepare(8);
    assert(s.lease.admit(grant(8), s.ready(7, 8)));
    s.prepare(9); // loss detected by a worker for 8 after a new source appears
    assert(s.run(8) == Read::PeerUnavailable && s.pending && s.live.acquired);
    assert(s.lastFence == 8 && !s.pins);
    s.prepare(UINT64_MAX);
    assert(s.lease.admit(grant(UINT64_MAX), s.ready(8, UINT64_MAX)));
    assert(s.run(UINT64_MAX) == Read::Complete);
    s.lease.retire(UINT64_MAX); // panel stop without another edge
    for (uint64_t id : {uint64_t(0), uint64_t(1), uint64_t(UINT64_MAX)}) {
        s.prepare(id);
        assert(!s.lease.admit(grant(id), s.ready(UINT64_MAX, id)));
    }
    Source t;
    assert(t.lease.admit(grant(7), t.ready(0, 7)));
    t.now = UINT64_MAX;
    t.lease.retire(7);
    t.live.generation = 8;
    assert(!t.lease.admit(grant(8), t.ready(7, 8)));
    t.now = 1;
    assert(!t.lease.admit(grant(8), t.ready(7, 8)));
    puts("clock mismatch, future IRQ, pending successor, panel stop and uint64 bounds passed");
}
} // namespace

int main() {
    incomplete();
    failures();
    lifetime();
    rearmSweep();
    boundaries();
    printf("lease: 12 omitted facts blocked, unproven resumption commands 0/2,"
           " silent loss fenced 1/1, failures 7/7, valid replacement 1/1, bytes %zu\n",
           sizeof(GeniLease<Source>));
}
