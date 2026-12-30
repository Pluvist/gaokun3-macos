// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "GaokunStylusPressure.h"
#include "Himax/GaokunPenTransport.h"
#include "GaokunPenRange.h"
#include "GaokunPenMap.h"
#include "GaokunPenTip.h"
#include "GaokunPenFusion.h"
#include "GaokunPenReport.h"
#include "GaokunPenPalm.h"

namespace gkpen {
// A capture owner must independently establish these for one generation.
// This implementation is for the clockwise desktop and HPP3 only.
struct PenSetup {
    PenPitch panel = PenPitch::Unknown;
    Hpp3Mode mode = Hpp3Mode::Unknown;
    uint32_t positionAgeUs = 0, pressureAgeUs = 0;
    bool verifiedLandscape = false;
    Hpp3Order order = Hpp3Order::Direct; // opt in per generation, never infer from USB
};

// A synchronized observation belonging to one exact slave capture. Neither
// a peak, a positive IF0 value nor a master gate proves proximity or tip.
struct PenObservation {
    uint64_t generation = 0, captureUs = 0;
    MasterEvidence master{};
    bool proximityVerified = false, inRange = false;
    bool contactVerified = false, tipDown = false;
};

// One serialized owner for the IF0 queue, completed SPI20 reads and expiry.
// The sink must consume all bytes synchronously without reentering. False
// means no publication. Its lifetime includes any final release retry.
// No peripheral is acquired, reconfigured or registered by this class.
template<class Sink>
class PenPipeline {
    Sink &send;
    PenSetup setup{};
    PressureDescriptor descriptor{};
    PenRange range{};
    PenFusion fusion{};
    Hpp3Tip solver{};
    PenReport accepted{};
    PalmPen writing{};
    uint64_t epoch = 0, opened = 0, latest = 0, lastXY = 0;
    uint64_t newestOpen = 0, liftedThrough = 0, firstForceUs = 0;
    uint32_t clockHz = 0;
    bool enabled = false, seenXY = false, retry = false, seenLift = false;

    void retire() {
        enabled = false;
        retry = accepted.bytes[1] != 0;
        writing = {};
        solver.reset();
        range.reset();
        (void)fusion.disconnect(epoch);
    }

    bool release() {
        if (!retry) return true;
        PenReport lift = accepted;
        if (lift.release() && !send(lift.bytes, sizeof(lift.bytes))) return false;
        accepted = lift;
        retry = false;
        return true;
    }

    bool publish(const PenReport &next) {
        if (!send(next.bytes, sizeof(next.bytes))) {
            // Never replay a rejected press after the next physical lift.
            retire();
            return false;
        }
        accepted = next;
        return true;
    }

    // End contact at the last delivered coordinate without revoking proximity.
    bool liftTip() {
        solver.reset();
        writing = {};
        if (!(accepted.bytes[1] & 1)) return true;
        PenReport hover = accepted;
        hover.bytes[1] = 2;
        hover.bytes[6] = hover.bytes[7] = 0;
        return publish(hover);
    }

    // gk3pend InCell plays 0,1,2,3 on successive valid positions, then
    // holds 3. Slots have no individual timestamps. During the entire
    // first packet of a stroke, history could still predate the lift.
    uint16_t historical(const ForceMatch &f) const {
        if (setup.order == Hpp3Order::InCell && writing.tipDown && f.sampleUs > firstForceUs &&
            f.index < 3 && f.history.slots[0])
            return f.history.slots[f.index];
        return 0;
    }

    // The pressure solver sees the actual selected IF0 slot once, not the
    // normalized compatibility value. A gap may yield a lift before a move.
    bool emit(const PenEvents &batch, const PenObservation *proof = nullptr,
              const PenWire *wire = nullptr) {
        for (unsigned i = 0; i < batch.count; ++i) {
            const auto &p = batch.points[i];
            const auto &f = batch.matched;
            const bool current = proof && wire && i + 1 == batch.count && p.inRange;
            const bool qualified = current && proof->contactVerified && proof->tipDown && f.raw &&
                                   (!seenLift || f.sampleUs > liftedThrough);
            PenReport next = accepted;
            PalmPen candidate{};
            if (!p.inRange) {
                solver.reset();
                writing = {};
                if (!next.release()) continue;
            } else if (!current) {
                if (!liftTip()) return false;
                continue;
            } else {
                PenSample sample{p.x, p.y, true, true, qualified};
                if (qualified) {
                    sample.pressure = solver.step(interiorSignals(*wire),
                        {f.raw, f.freq1, f.freq2, setup.mode, historical(f)}, true);
                    sample.pressureValid = true;
                } else solver.reset();
                if (!next.update(sample)) continue;
                if (next.bytes[1] & 1)
                    candidate = {p.x, p.y, proof->captureUs, f.sampleUs,
                                 true, true, true, true, epoch};
            }
            if (!publish(next)) return false;
            if (candidate.tipDown && !writing.tipDown) firstForceUs = candidate.tipUs;
            writing = candidate;
        }
        return true;
    }

public:
    explicit PenPipeline(Sink &sink) : send(sink) {}
    PenPipeline(const PenPipeline &) = delete;
    PenPipeline &operator=(const PenPipeline &) = delete;
    bool active() const { return enabled; }
    bool releasePending() const { return retry; }
    const PalmPen *writer() const {
        // A fresh queued IF0 keeps the stroke alive, but cannot renew
        // the last XY/pressure pair for palm decisions before its match.
        return writing.tipDown && latest - writing.tipUs <= setup.pressureAgeUs ? &writing : nullptr;
    }
    const PenReport &lastReport() const { return accepted; }

    // Reject a stale open without retiring a healthy successor. Do not arm a
    // new epoch until the old sink has accepted the final lift.
    bool begin(const spi20::Peer &peer, uint64_t nowUs, PenSetup cfg,
               const uint8_t *if0Descriptor, unsigned length) {
        if (peer.generation <= epoch || peer.generation < newestOpen) return false;
        // A rejected lift can delay activation. Allow retrying this open,
        // but never accept an older queued lease while the old epoch drains.
        newestOpen = peer.generation;
        retire();
        if (!release()) return false;
        epoch = peer.generation;
        clockHz = peer.validatedHz(epoch);
        const uint16_t maxRaw = Hpp3Force::maximum(cfg.mode);
        if (!clockHz || !cfg.verifiedLandscape || !cfg.positionAgeUs || !cfg.pressureAgeUs ||
            (cfg.panel != PenPitch::Boe && cfg.panel != PenPitch::Csot) ||
            !maxRaw ||
            (cfg.order != Hpp3Order::Direct && cfg.order != Hpp3Order::InCell) ||
            !descriptor.select(if0Descriptor, length)) return false;
        (void)fusion.restart(epoch, nowUs, {cfg.positionAgeUs, cfg.pressureAgeUs, maxRaw});
        setup = cfg;
        opened = latest = nowUs;
        seenXY = seenLift = false;
        enabled = true;
        return true;
    }

    bool disconnect(uint64_t id) {
        if (id != epoch) return false;
        retire();
        return release();
    }

    // Call during silence and before any palm decision, including after
    // disconnect until releasePending() clears. Always pass the live lease.
    bool service(uint64_t id, const spi20::Peer &peer, uint64_t nowUs) {
        if (id != epoch) return false;
        if (!enabled) { (void)release(); return false; }
        if (nowUs < latest || peer.validatedHz(epoch) != clockHz) {
            (void)disconnect(id);
            return false;
        }
        latest = nowUs;
        if (seenXY && nowUs - lastXY > setup.positionAgeUs) range.reset();
        return emit(fusion.poll(id, nowUs));
    }

    bool pressure(FusionTime t, const spi20::Peer &peer, const uint8_t *packet, unsigned n) {
        if (!service(t.generation, peer, t.nowUs)) return false;
        if (t.sampleUs < opened || t.sampleUs > t.nowUs ||
            t.nowUs - t.sampleUs > setup.pressureAgeUs) return false;
        // Other collections on the same endpoint do not identify a pen.
        if (!packet || !n || packet[0] != reportId) return false;
        return descriptor.deliver(packet, n, [&](const uint8_t *p, unsigned) {
            const auto slot = [&](unsigned i) {
                const uint16_t raw = uint16_t(p[3 + 2*i] | (unsigned(p[4 + 2*i]) << 8));
                // Keep positive amplitudes raw for one conversion in step().
                return Hpp3Force::scale(raw, setup.mode) ? raw : uint16_t(0);
            };
            const uint16_t newest = slot(3);
            ForceHistory history{};
            if (setup.order == Hpp3Order::InCell && newest) {
                for (unsigned i = 0; i < 3; ++i) {
                    history.slots[i] = slot(i);
                    if (history.slots[i] > Hpp3Force::maximum(setup.mode)) {
                        history = {}; // unusable history, retain the Direct path
                        break;
                    }
                }
            }
            return emit(fusion.pressure(t, newest, p[1], p[2], history));
        });
    }

    bool frame(uint64_t id, const spi20::Peer &peer, spi20::Read read,
               PenObservation proof, uint64_t nowUs) {
        static_assert(PenWire::frameBytes == spi20::wireBytes);
        if (!service(id, peer, nowUs)) return false;
        if (read.status == spi20::Read::NoEdge) return true;
        if (read.status != spi20::Read::Complete || !read.wire) {
            (void)disconnect(id);
            return false;
        }
        const auto capture = read.irqUs;
        if (read.generation != id || capture < opened || capture > nowUs ||
            nowUs - capture > setup.positionAgeUs || (seenXY && capture < lastXY)) return false;
        const bool paired = proof.generation == id && proof.captureUs == capture;
        const bool present = proof.proximityVerified && proof.inRange;
        // A confirmed tip-up excludes both cached and late IF0 samples
        // through this capture, even if the first report was already hover.
        // Keep later samples that overtook this frame in the other queue.
        if (paired && present && proof.contactVerified && !proof.tipDown) {
            liftedThrough = capture;
            seenLift = true;
        }
        // A paired correction can revoke proximity or just the tip. Never
        // move, refresh the capture, or count a duplicate toward admission.
        if (seenXY && capture == lastXY) {
            if (!paired || !accepted.bytes[1]) return false;
            if (present) {
                if (!proof.contactVerified || proof.tipDown || !(accepted.bytes[1] & 1))
                    return false;
                return liftTip();
            }
        }
        lastXY = capture;
        seenXY = true;
        const FusionTime t{id, capture, nowUs};
        const auto invalidate = [&] {
            // PenFusion fences both queues through dispatch on leave. Keep
            // older queued captures from warming the freshly reset PenRange.
            lastXY = nowUs;
            range.reset();
            return emit(fusion.position(t, {}));
        };
        if (!paired || proof.master.us < opened || !present) return invalidate();
        const PenWire w = PenWire::parse(read.wire, spi20::wireBytes);
        const auto admission = range.observe(capture, w, proof.master);
        if (admission == PenRange::Result::Unverified) return invalidate();
        if (admission != PenRange::Result::Candidate) return emit(fusion.position(t, {}));
        const MappedTip tip = mapTipLandscape(estimateTip(w), setup.panel);
        if (!tip.valid) return invalidate();
        return emit(fusion.position(t, {tip.x, tip.y, true, true}), &proof, &w);
    }
};
} // namespace gkpen
