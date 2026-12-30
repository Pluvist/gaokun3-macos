// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>

namespace gkpen {
// Offline admission policy. Both sources must use the same display axes
// (0..65535). Contact major and its threshold share a calibrated 0..65535
// scale. GkContact alone does not provide a verified footprint.
struct PalmCalibration {
    int32_t radiusX = 0, radiusY = 0, minMajor = 0;
    uint32_t positionAgeUs = 0, tipAgeUs = 0; // inclusive limits
    bool verified = false;
    uint64_t generation = 0; // current PenFusion session, zero while unready
};

// Supply only the current matched pair, in mapTipLandscape coordinates.
// PenPoint alone lacks capture times and independent tip confirmation.
// Revoke this snapshot on lift, invalidation, timeout or disconnect.
struct PalmPen {
    int32_t x = 0, y = 0;
    uint64_t positionUs = 0, tipUs = 0; // independent capture times on one clock
    bool positionVerified = false, inRange = false;
    bool tipVerified = false, tipDown = false; // matched tip state, never raw IF0
    uint64_t generation = 0; // both inputs tagged at capture
};

struct PalmContact {
    uint32_t tracking = 0; // unique for this lifetime, including across slot reuse
    int32_t x = 0, y = 0, major = 0;
    bool verified = false; // position and footprint
};

class PenPalm {
    static constexpr unsigned capacity = 10; // Himax contacts
    uint32_t tracks[capacity]{};
    unsigned active = 0;
    uint16_t blocked = 0;

    static bool normalized(int32_t v) { return v >= 0 && v <= 65535; }
    static uint64_t square(int64_t v) { return uint64_t(v * v); }

    static bool writing(const PalmCalibration &c, const PalmPen *p, uint64_t nowUs) {
        if (!p || !c.verified || !c.generation || p->generation != c.generation) return false;
        // As in PenFusion, a newer tip cannot apply to queued older XY.
        // Compare ages across rollover. Clock resets require a new session.
        const uint64_t xyAge = nowUs - p->positionUs, tipAge = nowUs - p->tipUs;
        return c.positionAgeUs && c.tipAgeUs && xyAge <= tipAge &&
               xyAge <= c.positionAgeUs && tipAge <= c.tipAgeUs &&
               c.radiusX > 0 && normalized(c.radiusX) &&
               c.radiusY > 0 && normalized(c.radiusY) &&
               c.minMajor > 0 && normalized(c.minMajor) &&
               p->positionVerified && p->inRange && p->tipVerified && p->tipDown &&
               normalized(p->x) && normalized(p->y);
    }

    static bool nearPalm(const PalmContact &t, const PalmPen &p, const PalmCalibration &c) {
        if (!t.verified || !normalized(t.x) || !normalized(t.y) ||
            !normalized(t.major) || t.major < c.minMajor) return false;
        const uint64_t xx = square(t.x - p.x), yy = square(t.y - p.y);
        const uint64_t rx = square(c.radiusX), ry = square(c.radiusY);
        // Inclusive ellipse. Each product fits, their sum might not.
        return yy <= ry && xx * ry <= (ry - yy) * rx;
    }

public:
    // The touch owner feeds every complete, ordered snapshot, even while
    // disabled. Skip transport duplicates and retried errors. A set bit i hides
    // contacts[i] in addition to any existing palm rejection. Once admitted
    // or hidden, a track keeps that decision until lift, replacement or cancel.
    // Drop malformed snapshots as cancellations, as in GaokunDigitizer.
    [[nodiscard]] uint16_t frame(const PalmContact *contacts, unsigned count, bool cancel,
                                 uint64_t nowUs, const PalmPen *pen, const PalmCalibration &cal) {
        if (cancel || count > capacity || (count && !contacts)) count = 0;
        const bool down = count && writing(cal, pen, nowUs);
        uint16_t next = 0;
        for (unsigned i = 0; i < count; ++i) {
            const auto &t = contacts[i];
            for (unsigned j = 0; j < i; ++j) {
                if (contacts[j].tracking == t.tracking) {
                    active = blocked = 0;
                    return 0;
                }
            }
            unsigned old = 0;
            while (old < active && tracks[old] != t.tracking) ++old;
            if (old < active ? (blocked & (1u << old)) != 0 : down && nearPalm(t, *pen, cal))
                next |= uint16_t(1u << i);
        }
        for (unsigned i = 0; i < count; ++i) tracks[i] = contacts[i].tracking;
        active = count;
        blocked = next;
        return next;
    }
};
} // namespace gkpen
