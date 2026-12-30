// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "GaokunGeniSpi.h"
#include "Himax/GaokunPenTransport.h"

// Requires an independent platform owner. Only the address-independent
// transferFifo operation is shared with SPI6. Never use its session or setup.
namespace gkpen::spi20 {

// Bind the owner's verified SPI20 snapshot to its acquisition epoch.
// The engine record must remain immutable while pinned.
struct FifoSnapshot {
    uint64_t generation = 0;
    const GaokunGeniSpi::Info *engine = nullptr;
};

namespace geni_detail {
namespace se = GaokunGeniSpi;

// The board helper has an iteration cap, not a clock. Gate every operation,
// including its bounded cancel/abort path. Once stopped, return unavailable
// to the helper, discard its result and leave recovery to the pinned owner.
template<class Owner>
struct Window {
    Owner &bus;
    uint64_t generation, deadline, last;
    uint32_t hz, wireUs;
    uint64_t submitted = 0;
    bool started = false, stopped = false, tail = false, cancelling = false;

    bool allowed() {
        if (stopped) return false;
        const uint64_t now = bus.nowUs();
        if (now < last || now > deadline || (!started && deadline - now < wireUs) ||
            bus.peer().validatedHz(generation) != hz)
            stopped = true;
        last = now;
        return !stopped;
    }

    uint32_t read(uint32_t reg) {
        if (!allowed()) return UINT32_MAX;
        const uint32_t value = bus.read(reg);
        if (reg != se::kGeniRxFifo0 && value == UINT32_MAX) stopped = true;
        if (reg == se::kGeniMIrqStatus && !cancelling &&
            (value & (se::kMIrqCancelDone | se::kMIrqAbortDone))) stopped = true;
        // Never infer a 3-byte final word from the requested length alone.
        if (reg == se::kGeniRxFifoStatus && (value & se::kRxFifoWcMask))
            tail = (value & se::kRxFifoLast) &&
                   ((value >> 28) & se::kRxFifoLastValidMask) == wireBytes % 4;
        return value;
    }

    void write(uint32_t reg, uint32_t value) {
        if (!allowed()) return;
        if (reg == se::kGeniMCmd0) {
            started = true;
            submitted = last;
        }
        if (reg == se::kGeniMCmdCtrl) cancelling = true;
        if (reg == se::kGeniTxFifo0 && last == deadline) {
            stopped = true;
            return;
        }
        bus.write(reg, value);
    }

    void delayUs(unsigned us) {
        if (allowed() && us <= deadline - last) bus.delayUs(us);
        else stopped = true;
    }
};
} // namespace geni_detail

// One serialized worker with caller-owned RX storage. takeEdge/peer/nowUs
// are cached, nonblocking operations. tryPin only borrows an already owned,
// configured FIFO and must keep the mapping and configuration stable until
// unpin. False means no bus access. lostEdge must quarantine the matching
// generation synchronously before reuse, even for an expired unserved edge.
template<class Owner>
[[nodiscard]] Read readGeniFrame(Owner &owner, uint8_t (&rx)[wireBytes], unsigned pollLimit) {
    namespace se = GaokunGeniSpi;
    struct Reader {
        Owner &bus;
        unsigned limit;
        Edge event;
        uint32_t hz = 0;
        uint64_t last = 0;
        bool pinned = false;

        Edge takeEdge() const { return event; }
        Peer peer() {
            const Peer p = bus.peer();
            if (!hz) hz = p.validatedHz(event.generation);
            return p;
        }
        uint64_t nowUs() { return last = bus.nowUs(); }

        Completion transfer(uint64_t generation, const uint8_t *tx, uint8_t *out,
                            size_t len, uint64_t deadline) {
            if (!limit || !hz || tx != readEvent || !out || len != wireBytes ||
                generation != event.generation || deadline != event.deadlineUs) return {};
            if (!pinned && !bus.tryPin(generation)) return {Completion::BusyBeforeStart};
            pinned = true;
            if (bus.peer().validatedHz(generation) != hz) return {};

            // Independent owner's current, verified FIFO snapshot. The board
            // probe uses 6/8-bit depth fields and requires 32-bit FIFO words.
            const FifoSnapshot snapshot = bus.fifoInfo();
            if (!snapshot.engine || snapshot.generation != generation) return {};
            const se::Info &info = *snapshot.engine;
            if (info.protocol != se::kProtoSpi || info.fifoDisabled || info.fifoWidthBits != 32 ||
                (info.ifDisable & se::kFifoIfDisable) ||
                (info.geniStatus & (se::kStatusMActive | se::kStatusSActive)) ||
                info.txFifoDepth < 4 || info.txFifoDepth > 255 ||
                info.rxFifoDepth < 4 || info.rxFifoDepth > 255 ||
                info.dmaModeEn || info.gsiBefore || (info.dmaDebug & se::kDmaBusy)) return {};

            const unsigned wireUs = (wireBytes * 8000000U + hz - 1) / hz;
            geni_detail::Window<Owner> io{bus, generation, deadline, last, hz, wireUs};
            se::TransferStats st{};
            const char *err = se::transferFifo(io, info, readEvent, out, wireBytes,
                                               /*keepCs=*/false, limit, st);
            if (!io.allowed()) return {};
            if (err && !io.started && !strcmp(err, "se-busy")) return {Completion::BusyBeforeStart};
            if (err || !io.started || !io.tail || io.cancelling || st.cancelled ||
                !(st.lastIrq & se::kMIrqCmdDone) ||
                (st.lastStatus & (se::kStatusMActive | se::kStatusSActive)) ||
                st.txBytes != wireBytes || st.rxBytes != wireBytes ||
                io.last - io.submitted < wireUs - 1)
                return {Completion::Fault, st.rxBytes};
            return {Completion::Done, st.rxBytes};
        }
    } reader{owner, pollLimit, owner.takeEdge()};

    Read frame = readFrame(reader, rx);
    if (frame.status != Read::NoEdge && frame.status != Read::Complete)
        owner.lostEdge(reader.event, frame.status);
    if (reader.pinned) owner.unpin();
    // Dropping the last pin may itself finish a pending teardown. Recheck
    // publication here. Queued consumers must still validate on delivery.
    if (frame.status == Read::Complete) {
        const uint64_t end = owner.nowUs();
        if (owner.peer().validatedHz(frame.generation) != reader.hz)
            frame = {Read::PeerUnavailable};
        else if (end < reader.last || end > reader.event.deadlineUs)
            frame = {Read::Expired};
        if (!frame.wire) owner.lostEdge(reader.event, frame.status);
    }
    return frame;
}

} // namespace gkpen::spi20
