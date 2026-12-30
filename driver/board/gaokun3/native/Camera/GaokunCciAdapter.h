// SPDX-License-Identifier: BSD-2-Clause-Patent
// Adapter for the authentic GaokunCamera HUD snapshot.
// This header performs no hardware operation. It only converts values already
// published by gaokun_camera_get_hud_stats into CameraSensor samples.
#ifndef GKCAM_DCCI_ADAPTER_H
#define GKCAM_DCCI_ADAPTER_H

#include "CameraSensor.h"

#include <stdint.h>

namespace gkcam::dcci {

// cciRunQueue in the pinned source returns -1 for a NACK, -2 when no
// completion bit arrives, and -3 for another CCI/FIFO error. These are
// statuses only. The adapter never retries or touches the controller.
enum class CciFailure : int32_t {
  AckLost = -1,
  NoCompletion = -2,
  BusError = -3,
};

// Exact fields exported by GaokunCamera.cpp. The six sensor fields use the
// upstream convention: a non-negative value is the read value, and a negative
// value is the cciRunQueue/CCI FIFO status returned by that read.
struct HudStats {
  int stage = 0;
  uint32_t detail = 0;
  uint32_t gdsc = 0;
  uint32_t cci1_version = 0;
  uint32_t cci2_version = 0;
  int32_t front_hi846 = 0;
  int32_t front_s5k4h7 = 0;
  int32_t front_eeprom = 0;
  int32_t rear_ov13b10 = 0;
  int32_t rear_s5k3l6 = 0;
  int32_t rear_eeprom = 0;
  uint32_t elapsed_ms = 0;
};

// This is the ABI of the pinned GaokunCamera.cpp export. A caller may pass
// this function directly to snapshotHudStats, or use the .cpp integration
// entry point supplied with this adapter.
using HudStatsReader = void (*)(int *, uint32_t *, uint32_t *, uint32_t *,
                                uint32_t *, int32_t *, int32_t *, int32_t *,
                                int32_t *, int32_t *, int32_t *, uint32_t *);

inline void snapshotHudStats(HudStatsReader reader, HudStats *out) {
  if (!out) return;
  *out = {};
  if (!reader) return;
  reader(&out->stage, &out->detail, &out->gdsc, &out->cci1_version,
         &out->cci2_version, &out->front_hi846, &out->front_s5k4h7,
         &out->front_eeprom, &out->rear_ov13b10, &out->rear_s5k3l6,
         &out->rear_eeprom, &out->elapsed_ms);
}

// cameraWorker publishes stage 9 with release semantics after both selected
// routes have completed. A positive non-final stage can contain stale fields.
// The collector must still associate this snapshot with the current boot.
inline ProbeStatus decodeHud(Position position, const HudStats &s, Detection *out) {
  const ProbePlan plan = probePlan(position);
  if (!out || plan.count != 2) return ProbeStatus::InvalidInput;
  if (s.stage < 0) return ProbeStatus::ReadError;
  if (s.stage != 9) return ProbeStatus::MissingResponse;
  const bool front = position == Position::Front;
  const int32_t values[2] = {front ? s.front_hi846 : s.rear_ov13b10,
                             front ? s.front_s5k4h7 : s.rear_s5k3l6};
  if (!values[0] && !values[1]) return ProbeStatus::MissingResponse;

  // Both addresses are probed even on a board with only one fitted part.
  // Only an explicit NACK on the alternate address may accompany a match.
  // The generic decoder still rejects every failed read it is given.
  uint8_t bytes[2][4]{};
  CciSample samples[2]{};
  size_t count = 0;
  for (unsigned i = 0; i < 2; ++i) {
    if (values[i] == int32_t(CciFailure::AckLost)) continue;
    if (values[i] < 0) return ProbeStatus::ReadError;
    if (!values[i]) continue;
    const auto &c = plan.candidates[i];
    const unsigned n = c.platform_bytes;
    const uint32_t value = uint32_t(values[i]);
    if (!n || n > 4 || (n < 4 && (value >> (n * 8)) != 0))
      return ProbeStatus::InvalidInput;
    for (unsigned j = 0; j < n; ++j) {
      const unsigned shift = c.byte_order == ByteOrder::Little ? j : n - j - 1;
      bytes[i][j] = uint8_t(value >> (8 * shift));
    }
    samples[count++] = {c.controller, c.master, c.address, c.id_register,
                        c.platform_bytes, bytes[i], 0};
  }
  if (!count) return ProbeStatus::ReadError;
  const auto result = decodeProbe(plan, samples, count, out);
  return result == ProbeStatus::NoMatch && (values[0] < 0 || values[1] < 0)
             ? ProbeStatus::ReadError : result;
}

}  // namespace gkcam::dcci
#endif
