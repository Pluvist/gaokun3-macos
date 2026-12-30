// SPDX-License-Identifier: BSD-2-Clause-Patent
// Runtime bridge for the existing GaokunCamera HUD export.
#include "GaokunCciAdapter.h"

extern "C" void gaokun_camera_get_hud_stats(
    int *, uint32_t *, uint32_t *, uint32_t *, uint32_t *, int32_t *, int32_t *,
    int32_t *, int32_t *, int32_t *, int32_t *, uint32_t *);

extern "C" uint8_t gaokun_camera_decode_sensor(uint8_t position,
                                                  gkcam::Detection *out) {
  gkcam::dcci::HudStats stats{};
  gkcam::dcci::snapshotHudStats(gaokun_camera_get_hud_stats, &stats);
  const gkcam::Position p = static_cast<gkcam::Position>(position);
  return static_cast<uint8_t>(gkcam::dcci::decodeHud(p, stats, out));
}