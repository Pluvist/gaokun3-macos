// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "Himax/GaokunPenGeniReader.h"

namespace gkpen::spi20 {

// Supplied by the independent THPB owner, never derived from an IC ID,
// SPI6 setup, IF0, or a successful FIFO command. All fields default closed.
struct ThpbGrant {
    uint64_t generation = 0;
    uint32_t clockHz = 0;
    bool exclusiveSp21 = false, powerClockMuxVerified = false;
    bool packedPioVerified = false, panelCascadeStreaming = false;
    bool fallingGpio39 = false, boundedRecoveryAvailable = false;
};

// One fresh handover, including on initial admission (retired == 0).
// Verify the entire handover, including the grant, after retiring the previous
// lease and before arming the next capture source. Stamp verifiedUs at that
// observation, on the edge clock. A cancel/abort or unpin cannot supply it.
struct ThpbRearm {
    uint64_t retired = 0, generation = 0, verifiedUs = 0;
    bool workDrained = false, engineIdle = false, csInactive = false;
    bool fifosEmpty = false, irqPendingCleared = false, irqDeasserted = false;
};

// One persistent, serialized worker. Owner retains all physical ownership,
// implements the reader's pin contract and reports cached peer changes.
// quarantine(id) synchronously fences only id, including while pinned. It
// must not wait for this worker, unmap, reclaim or attempt recovery here.
// consume() finishes synchronously before RX reuse. Neither callback may
// reenter the worker. The platform must separately signal retire on stop,
// reset, silence beyond its proven bound, or reconfiguration.
template<class Owner>
class GeniLease {
    Owner &owner;
    // Strict lower bound for the next capture while active, for proof of
    // recovery while closed. A timestamp tie cannot prove the order.
    uint64_t epoch = 0, floorUs = 0;
    uint32_t hz = 0; // zero while quarantined or never admitted
    bool servicing = false;

    // Adapt only the ownership boundary. Keep the existing FIFO transaction,
    // validation, polling budget, pre-submit retry and cleanup unchanged.
    struct Borrow {
        GeniLease &lease;
        Edge event;
        Edge takeEdge() const { return event; }
        Peer peer() const { return lease.current(); }
        uint64_t nowUs() const { return lease.owner.nowUs(); }
        bool tryPin(uint64_t id) { return lease.owner.tryPin(id); }
        void unpin() { lease.owner.unpin(); }
        FifoSnapshot fifoInfo() const { return lease.owner.fifoInfo(); }
        uint32_t read(uint32_t reg) { return lease.owner.read(reg); }
        void write(uint32_t reg, uint32_t v) { lease.owner.write(reg, v); }
        void delayUs(unsigned us) { lease.owner.delayUs(us); }
        void lostEdge(Edge e, Read::Status) { lease.retire(e.generation); }
    };

    Peer current() const {
        if (!hz) return {};
        const Peer p = owner.peer();
        return p.validatedHz(epoch) == hz ? p : Peer{};
    }

    void fenceTime() {
        const uint64_t now = owner.nowUs();
        if (now > floorUs) floorUs = now;
    }

    Read::Status dispatch(uint8_t (&rx)[wireBytes], unsigned limit) {
        // Cached dequeue must leave every successor's queue alone. Check
        // liveness after it even if no current IRQ was returned.
        const Edge e = owner.takeEdge(epoch);
        if (!current().generation) {
            retire(epoch);
            return Read::PeerUnavailable;
        }
        if (e.generation != epoch) return Read::NoEdge; // absent or retired callback
        if (e.irqUs <= floorUs) {
            retire(epoch); // ambiguous duplicate or old event, never read twice
            return Read::Expired;
        }
        Borrow borrow{*this, e};
        const Read r = readGeniFrame(borrow, rx, limit);
        if (r.status != Read::Complete) return r.status;
        const Peer peer = current();
        if (!peer.generation) {
            retire(epoch);
            return Read::PeerUnavailable;
        }
        floorUs = r.irqUs; // never advance the fence from a failed/future IRQ
        owner.consume(peer, r);
        return r.status;
    }

public:
    explicit GeniLease(Owner &source) : owner(source) {}
    GeniLease(const GeniLease &) = delete;
    GeniLease &operator=(const GeniLease &) = delete;

    bool admit(const ThpbGrant &g, const ThpbRearm &r) {
        if (hz || servicing || g.generation <= epoch || !g.clockHz ||
            !g.exclusiveSp21 || !g.powerClockMuxVerified || !g.packedPioVerified ||
            !g.panelCascadeStreaming || !g.fallingGpio39 || !g.boundedRecoveryAvailable ||
            r.retired != epoch || r.generation != g.generation || r.verifiedUs <= floorUs ||
            !r.workDrained ||
            !r.engineIdle || !r.csInactive || !r.fifosEmpty || !r.irqPendingCleared ||
            !r.irqDeasserted)
            return false;
        const uint64_t now = owner.nowUs();
        if (r.verifiedUs > now || owner.peer().validatedHz(g.generation) != g.clockHz)
            return false;
        epoch = g.generation;
        floorUs = now; // only edges strictly after admission
        hz = g.clockHz;
        return true;
    }

    void retire(uint64_t id) {
        if (!hz || id != epoch) return;
        hz = 0;
        const bool busy = servicing;
        servicing = true;
        owner.quarantine(id);
        fenceTime();
        servicing = busy;
    }

    [[nodiscard]] Read::Status service(uint64_t id, uint8_t (&rx)[wireBytes], unsigned limit) {
        if (!hz || id != epoch || servicing) return Read::NoEdge;
        servicing = true;
        const auto status = dispatch(rx, limit);
        if (!hz) fenceTime(); // include unpin after a fault under the pin
        servicing = false;
        return status;
    }
};
} // namespace gkpen::spi20
