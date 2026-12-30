// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "HimaxFrame.h"

// One owned snapshot. Serialize decode and lookup, and clear together with
// PenRange on loss of ownership. No wire or solver pointers escape.
struct GkHxMaster {
    uint64_t us;
    uint32_t seq;
    uint16_t noise;
    uint64_t touched[40];
};

#ifdef __cplusplus
extern "C"
#endif
// Use in place of gk_hx_decode, once per read. Same return value and contacts.
// The owner supplies monotonic capture time and a deduplicated, skip-zero
// master sequence. Pass seq=0 if either is unknown or the read was repeated.
int gk_hx_decode_master(void *state, const uint16_t *frame, size_t length,
                        struct GkContact contacts[10], uint64_t us, uint32_t seq,
                        struct GkHxMaster *out);

#ifdef __cplusplus
#include "../GaokunPenRange.h"
namespace gkpen {
// TX1 in native sensor axes. PenRange checks the centre signal and age.
[[nodiscard]] inline MasterEvidence masterEvidence(const GkHxMaster &m,
                                                    const PenWire &w) noexcept {
    if (!m.seq || w.status != PenWire::Status::Signal || !w.tx1.available()) return {};
    const unsigned r = w.tx1.anchorRow(), c = w.tx1.anchorCol();
    // hx_prepare_frame_baseline explicitly masks the non-sensor cell (0,0).
    if (r >= 40 || c >= 60 || (!r && !c)) return {};
    return {m.us, m.seq, m.noise, ((m.touched[r] >> c) & 1U) != 0};
}
} // namespace gkpen
#endif
