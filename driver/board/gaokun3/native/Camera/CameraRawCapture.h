// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

#include "CameraIspHistory.h"
#include "CameraRaw.h"
#include "CameraSlots.h"

namespace gkcam {

// The backend captures these fields after draining the previous route and
// before arming slot zero. They cannot be inferred from an active control page.
struct RawBoundary {
    slots::Access access;
    uint64_t priorSequence, startNs;
    RawPacking packing;
};

// Immutable snapshots and a private, coherently copied buffer. The producer
// must exclude reuse of this copy until synchronous submission has returned.
struct RawPublication {
    slots::Sample before, after;
    slots::RawCopy copy;
    const slots::Receipt *receipt;
};

namespace raw_capture_detail {

// Measure the scene independently of the AWB acceptance boundary. A dark
// area crossing that boundary must not suddenly dilute a bright reference.
// Use the middle half of unclipped patch levels so small moving objects
// cannot set the correction strength for the whole frame.
struct Exposure {
    // Restore full colour by G10=48 on a uniform chart. Patch G14 is even
    // (eight green sites), so a bucket spans two G14 codes.
    uint16_t bins[129]{};
    unsigned count = 0;

    void add(unsigned green) {
        const unsigned floor = history_detail::minGreen;
        const unsigned excess = green > floor ? green - floor : 0;
        ++bins[excess < 256 ? excess / 2 : 128];
        ++count;
    }

    uint16_t blsQ9() const {
        if (!count) return 0;
        const unsigned trim = count / 4, keep = count - 2 * trim;
        unsigned seen = 0, sum = 0;
        for (unsigned i = 0; i <= 128 && seen < count - trim; ++i) {
            const unsigned start = seen < trim ? trim : seen;
            seen += bins[i];
            const unsigned end = seen < count - trim ? seen : count - trim;
            if (end > start) sum += (end - start) * i;
        }
        // Smoothstep avoids amplifying one-code exposure noise at the ends.
        const float x = float(sum) / (128 * keep);
        return uint16_t(511.f * (1.f - x*x*(3.f - 2.f*x)) + .5f);
    }
};

// Sample a small 4x4 patch at the centre of each tile. All two-row Bayer
// phases contribute equally. Reject whole clipped patches before computing
// post-BLS linear means. This bounds the prepass to 12,288 photosites even
// at rear resolution. Never estimate the illuminant from rendered NV12.
inline IspStats measure(const Raw10View &src, uint16_t *rawBlsQ9 = nullptr) {
    const bool redFirst = src.sensor == Sensor::Ov13b10;
    const unsigned black = isp_detail::profiles[unsigned(src.sensor) - 1].black14 >> 4;
    history_detail::Neutrals chosen(src.sensor);
    Exposure exposure;
    for (size_t row = 0; row < 24; ++row) {
        const size_t y = ((2 * row + 1) * src.height / 48) & ~size_t(1);
        for (size_t col = 0; col < 32; ++col) {
            const size_t x = ((2 * col + 1) * src.width / 64) & ~size_t(3);
            unsigned r = 0, g = 0, b = 0;
            bool clipped = false;
            for (unsigned j = 0; j < 4 && !clipped; ++j) {
                const uint8_t *p = src.data + (y + j) * src.stride + x / 4 * 5;
                for (unsigned i = 0; i < 4; ++i) {
                    unsigned value = (unsigned(p[i]) << 2) | ((p[4] >> (i * 2)) & 3);
                    if (value <= black || value == 1023) { clipped = true; break; }
                    value -= black;
                    if ((i & 1) == (j & 1)) g += value;
                    else if (redFirst != bool(j & 1)) r += value;
                    else b += value;
                }
            }
            // Convert 10 to 14 bits and average 4 red, 8 green, 4 blue.
            if (!clipped) {
                if (rawBlsQ9) exposure.add(g * 2);
                chosen.add({uint16_t(r * 4), uint16_t(g * 2), uint16_t(b * 4), true});
            }
        }
    }
    if (rawBlsQ9) *rawBlsQ9 = exposure.blsQ9();
    return chosen.finish();
}

// Only invoked after the slot validator accepted the publication. Confirm
// the module-specific layout and output spans before the first pixel read.
inline bool render(const RawPublication &frame, Sensor sensor, IspHistory &history,
                   const Nv12Buffer &target, Nv12View &view, IspPlan &applied) {
    const auto &c = frame.before.page;
    const Raw10View input{sensor, RawPacking::Csi2Raw10, c.bayerOrder,
                          frame.copy.data, frame.copy.bytes, c.width, c.height,
                          c.lineBytes, c.stride, c.frameBytes};
    if (!raw_detail::valid(input, target)) return false;
    const auto generation = frame.before.access.generation;
    uint16_t rawBlsQ9 = 0;
    const IspObservation obs{generation, c.frameSeq, measure(input, &rawBlsQ9)};
    applied = history.update({sensor, generation, c.frameSeq}, &obs);
    // A rejected plan stays empty regardless of this frame's exposure.
    if (applied.kelvin) applied.rawBlsQ9 = rawBlsQ9;
    if (!renderRaw10(input, target, &applied, c.rotate180 != 0)) return false;
    view = {target.width, target.height,
            {target.y.data, target.y.stride, target.y.bytes},
            {target.uv.data, target.uv.stride, target.uv.bytes}};
    return true;
}

} // namespace raw_capture_detail
} // namespace gkcam
