// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>

namespace gkpen {
struct FusionLimits {
    uint32_t positionAgeUs, pressureAgeUs; // inclusive, supplied by the caller
    uint16_t rawMax;                       // established for this pen
};
struct FusionTime {
    uint64_t generation, sampleUs, nowUs;  // capture and dispatch on one clock
};
struct PenPosition {
    uint16_t x, y;                         // normalized 0..65535
    bool inRange, verified;                // geometry AND proximity verified
};
struct PenPoint {
    uint16_t x, y, pressure;               // all normalized 0..65535
    bool inRange;
    bool tip() const { return pressure != 0; }
};
// IF0 has one capture time. Keep optional older amplitudes with their
// packet, including its playback position when overtaken by the next IF0.
struct ForceHistory {
    uint16_t slots[3]{};
};
struct ForceMatch {
    uint64_t sampleUs = 0;
    uint16_t raw = 0;
    uint8_t freq1 = 0, freq2 = 0;
    ForceHistory history{};
    uint8_t index = 0; // matched positions, saturates at newest slot (3)
};
struct PenEvents {
    // Deliver in order. A gap can end the old stroke before a new position.
    PenPoint points[2]{};
    unsigned count = 0;
    ForceMatch matched{}; // only for a final in-range point with pressure
};

// Offline candidate. Serialize calls, including poll() during input silence.
// EGoTouchRev StylusPipeline::Process reads the latest BT sample per frame.
// IF0 and SPI20 need neither a common rate nor one packet per position.
class PenFusion {
    struct Clock {
        uint64_t us = 0;
        bool seen = false;
        // On a microsecond tie a release can revoke an active sample once.
        // Never let a duplicate positive sample undo that release.
        bool accept(FusionTime t, uint32_t age, bool revoke) {
            if (t.sampleUs < us || (seen && t.sampleUs == us && !revoke) ||
                t.sampleUs > t.nowUs || t.nowUs - t.sampleUs > age)
                return false;
            us = t.sampleUs;
            seen = true;
            return true;
        }
    };
    uint64_t generation = 0, lastNowUs = 0;
    Clock xy{}, force{};
    FusionLimits limits{};
    PenPoint current{};
    ForceMatch pending{}, previous{};
    bool enabled = false;

    void lift(PenEvents &out, bool leave) {
        pending = previous = {};
        if (!current.inRange || (!leave && !current.tip())) return;
        current.pressure = 0;
        current.inRange = !leave;
        out.points[out.count++] = current; // always at last verified XY
    }

public:
    // Generation tokens increase strictly, including after disconnect. A new
    // epoch may start at time zero. Missing calibration or ages fail closed.
    PenEvents restart(uint64_t next, uint64_t nowUs, FusionLimits config) {
        if (next <= generation) return {};
        PenEvents out = disconnect(generation);
        generation = next;
        lastNowUs = nowUs;
        xy = force = {nowUs, false};
        limits = config;
        enabled = limits.rawMax && limits.positionAgeUs && limits.pressureAgeUs;
        return out;
    }

    // Also used for forced cancellation. Only a restart can rearm input.
    PenEvents disconnect(uint64_t id) {
        PenEvents out{};
        if (id == generation) {
            enabled = false;
            lift(out, true);
        }
        return out;
    }

    PenEvents poll(uint64_t id, uint64_t nowUs) {
        if (!enabled || id != generation) return {};
        if (nowUs < lastNowUs) return disconnect(id);
        lastNowUs = nowUs;
        PenEvents out{};
        if (current.inRange && nowUs - xy.us > limits.positionAgeUs) {
            lift(out, true);
            xy = force = {nowUs, false}; // fence off both pre-gap queues
        } else if (pending.raw && nowUs - force.us > limits.pressureAgeUs) {
            lift(out, false);
        }
        return out;
    }

    // The newest slot alone controls contact eligibility and timeout.
    // Older amplitudes can neither start a stroke nor postpone a release.
    PenEvents pressure(FusionTime t, uint16_t raw, uint8_t f1 = 0, uint8_t f2 = 0,
                       ForceHistory history = {}) {
        PenEvents out = poll(t.generation, t.nowUs);
        const bool up = !raw || raw > limits.rawMax;
        if (!enabled || t.generation != generation ||
            !force.accept(t, limits.pressureAgeUs, up && pending.raw))
            return out;
        if (up) {
            lift(out, false);
        } else {
            previous = pending;
            pending = {t.sampleUs, raw, f1, f2, history};
        }
        return out;
    }

    PenEvents position(FusionTime t, PenPosition p) {
        PenEvents out = poll(t.generation, t.nowUs);
        const bool leave = !p.verified || !p.inRange;
        if (!enabled || t.generation != generation ||
            !xy.accept(t, limits.positionAgeUs, leave && current.inRange))
            return out;
        if (leave) {
            lift(out, true);
            xy = force = {t.nowUs, true};
        } else {
            // A newer IF0 completion can overtake queued XY on every frame.
            // Use at most one prior sample, or hover if neither is eligible.
            const auto match = [&](ForceMatch &packet) {
                out.matched = packet;
                if (packet.index < 3) ++packet.index;
            };
            if (force.us <= t.sampleUs && pending.raw) match(pending);
            else if (previous.raw && previous.sampleUs <= t.sampleUs &&
                     t.nowUs - previous.sampleUs <= limits.pressureAgeUs)
                match(previous);
            const uint16_t value = uint16_t((uint32_t(out.matched.raw) * 65535u +
                                            limits.rawMax / 2u) / limits.rawMax);
            current = {p.x, p.y, value, true};
            out.points[out.count++] = current;
        }
        return out;
    }
};
} // namespace gkpen
