// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "../board/gaokun3/native/Camera/GaokunCciAdapter.h"

#include <cstdio>
#include <stdint.h>

extern "C" uint8_t gaokun_camera_decode_sensor(uint8_t, gkcam::Detection *);

static int32_t g_front_hi846 = 0x0846;
static int32_t g_front_s5k4h7 = 0;
static int32_t g_rear_ov13b10 = 0;
static int32_t g_rear_s5k3l6 = 0;

extern "C" void gaokun_camera_get_hud_stats(
    int *st, uint32_t *det, uint32_t *gdsc, uint32_t *cci1, uint32_t *cci2,
    int32_t *fhi, int32_t *fs5k, int32_t *fee, int32_t *rov, int32_t *rs5k,
    int32_t *ree, uint32_t *ms) {
  *st = 9; *det = 0; *gdsc = 0; *cci1 = 0; *cci2 = 0;
  *fhi = g_front_hi846; *fs5k = g_front_s5k4h7; *fee = 0;
  *rov = g_rear_ov13b10; *rs5k = g_rear_s5k3l6; *ree = 0; *ms = 0;
}

int main() {
  gkcam::Detection d{};
  if (gaokun_camera_decode_sensor(0, &d) !=
          static_cast<uint8_t>(gkcam::ProbeStatus::Match) ||
      d.sensor != gkcam::Sensor::Hi846) {
    std::puts("integration front failure");
    return 1;
  }
  g_front_hi846 = -1;
  if (gaokun_camera_decode_sensor(0, &d) !=
      static_cast<uint8_t>(gkcam::ProbeStatus::ReadError)) {
    std::puts("integration status failure");
    return 1;
  }
  std::puts("DCCI integration test passed");
  return 0;
}
