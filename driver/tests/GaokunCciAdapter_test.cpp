// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "../board/gaokun3/native/Camera/GaokunCciAdapter.h"

#include <cstdio>

using namespace gkcam;
using namespace gkcam::dcci;
static int failures = 0;
#define CHECK(x) do { if (!(x)) { std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #x); ++failures; } } while (0)

static void test_front_and_rear_matches() {
  Detection d{};
  HudStats s{};
  s.stage = 9;
  s.front_hi846 = 0x0846;
  CHECK(decodeHud(Position::Front, s, &d) == ProbeStatus::Match);
  CHECK(d.sensor == Sensor::Hi846 && d.id_value == 0x0846);

  s = {};
  s.stage = 9;
  s.front_s5k4h7 = 0x487b0000;
  CHECK(decodeHud(Position::Front, s, &d) == ProbeStatus::Match);
  CHECK(d.sensor == Sensor::S5k4h7);

  s = {};
  s.stage = 9;
  s.rear_ov13b10 = 0x560d42;
  CHECK(decodeHud(Position::Rear, s, &d) == ProbeStatus::Match);
  CHECK(d.sensor == Sensor::Ov13b10 && d.position == Position::Rear);

  s = {};
  s.stage = 9;
  s.rear_s5k3l6 = 0x30c60000;
  CHECK(decodeHud(Position::Rear, s, &d) == ProbeStatus::Match);
  CHECK(d.sensor == Sensor::S5k3l6);
}

static void test_authentic_status_and_absence() {
  Detection d{};
  HudStats s{};
  s.stage = 9;
  CHECK(decodeHud(Position::Front, s, &d) == ProbeStatus::MissingResponse);

  s.front_hi846 = -1;
  CHECK(decodeHud(Position::Front, s, &d) == ProbeStatus::ReadError);

  s = {};
  s.stage = 9;
  s.front_hi846 = 0x1234;
  CHECK(decodeHud(Position::Front, s, &d) == ProbeStatus::NoMatch);

  s = {};
  s.stage = 9;
  s.front_hi846 = 0x0846;
  s.front_s5k4h7 = 0x487b0000;
  CHECK(decodeHud(Position::Front, s, &d) == ProbeStatus::Conflict);

  CHECK(decodeHud(static_cast<Position>(9), s, &d) == ProbeStatus::InvalidInput);
  CHECK(decodeHud(Position::Front, s, nullptr) == ProbeStatus::InvalidInput);
}

static void test_snapshot_reader_shape() {
  HudStats expected{};
  expected.stage = 9;
  expected.detail = 0x44;
  expected.cci1_version = 0x11;
  expected.cci2_version = 0x22;
  expected.front_hi846 = 0x0846;
  expected.front_s5k4h7 = -2;
  expected.front_eeprom = 0x1234;
  expected.rear_ov13b10 = 0x560d42;
  expected.rear_s5k3l6 = -3;
  expected.rear_eeprom = 0x5678;
  expected.elapsed_ms = 123;

  HudStatsReader reader = [](int *st, uint32_t *det, uint32_t *, uint32_t *v1,
                             uint32_t *v2, int32_t *fhi, int32_t *fs5k,
                             int32_t *fee, int32_t *rov, int32_t *rs5k,
                             int32_t *ree, uint32_t *ms) {
    *st = 9; *det = 0x44; *v1 = 0x11; *v2 = 0x22;
    *fhi = 0x0846; *fs5k = -2; *fee = 0x1234;
    *rov = 0x560d42; *rs5k = -3; *ree = 0x5678; *ms = 123;
  };
  HudStats got{};
  snapshotHudStats(reader, &got);
  CHECK(got.stage == expected.stage && got.detail == expected.detail);
  CHECK(got.cci1_version == expected.cci1_version && got.cci2_version == expected.cci2_version);
  CHECK(got.front_hi846 == expected.front_hi846 && got.front_s5k4h7 == expected.front_s5k4h7);
  CHECK(got.rear_ov13b10 == expected.rear_ov13b10 && got.rear_s5k3l6 == expected.rear_s5k3l6);
  CHECK(got.elapsed_ms == expected.elapsed_ms);
  snapshotHudStats(nullptr, &got);
  CHECK(got.stage == 0 && got.front_hi846 == 0);
}

int main() {
  test_front_and_rear_matches();
  test_authentic_status_and_absence();
  test_snapshot_reader_shape();
  if (failures) return 1;
  std::puts("DCCI adapter tests passed");
  return 0;
}