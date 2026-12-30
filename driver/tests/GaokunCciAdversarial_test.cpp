// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "../board/gaokun3/native/Camera/GaokunCciAdapter.h"

#include <cstdio>

using namespace gkcam;
using namespace gkcam::dcci;
static int failures = 0;
#define CHECK(x) do { if (!(x)) { std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #x); ++failures; } } while (0)

static void test_explicit_cci_failures() {
  Detection d{};
  HudStats s{};
  s.stage = 9;

  s.front_hi846 = static_cast<int32_t>(CciFailure::AckLost);
  CHECK(decodeHud(Position::Front, s, &d) == ProbeStatus::ReadError);


  s = {};
  s.stage = 9;
  s.front_hi846 = static_cast<int32_t>(CciFailure::NoCompletion);
  CHECK(decodeHud(Position::Front, s, &d) == ProbeStatus::ReadError);

  s = {};
  s.stage = 9;
  s.front_hi846 = static_cast<int32_t>(CciFailure::BusError);
  CHECK(decodeHud(Position::Front, s, &d) == ProbeStatus::ReadError);
}

static void test_route_and_width_rejections() {
  Detection d{};
  const uint8_t id[] = {0x46, 0x08};
  CciSample wrong_controller{1, 1, 0x20, 0x0f16, 2, id, 0};
  CciSample wrong_master{2, 0, 0x20, 0x0f16, 2, id, 0};
  CciSample wrong_address{2, 1, 0x21, 0x0f16, 2, id, 0};
  CciSample wrong_register{2, 1, 0x20, 0x0f17, 2, id, 0};
  const CciSample wrong_routes[] = {wrong_controller, wrong_master,
                                    wrong_address, wrong_register};
  for (const CciSample &sample : wrong_routes) {
    CHECK(decodeProbe(probePlan(Position::Front), &sample, 1, &d) ==
          ProbeStatus::WrongRoute);
  }
  CciSample short_ack{2, 1, 0x20, 0x0f16, 1, id, 0};
  CHECK(decodeProbe(probePlan(Position::Front), &short_ack, 1, &d) ==
        ProbeStatus::InvalidInput);
}

static void test_dual_response_is_conflict() {
  Detection d{};
  HudStats front{};
  front.stage = 9;
  front.front_hi846 = 0x0846;
  front.front_s5k4h7 = 0x487b0000;
  CHECK(decodeHud(Position::Front, front, &d) == ProbeStatus::Conflict);

  HudStats rear{};
  rear.stage = 9;
  rear.rear_ov13b10 = 0x560d42;
  rear.rear_s5k3l6 = 0x30c60000;
  CHECK(decodeHud(Position::Rear, rear, &d) == ProbeStatus::Conflict);
}

static void test_finished_probe_and_copy() {
  Detection result{};
  HudStats data{};
  data.front_hi846 = 0x0846;
  data.front_s5k4h7 = -1;
  CHECK(decodeHud(Position::Front, data, &result) == ProbeStatus::MissingResponse);
  data.stage = -1;
  CHECK(decodeHud(Position::Front, data, &result) == ProbeStatus::ReadError);
  data.stage = 9;
  CHECK(decodeHud(Position::Front, data, &result) == ProbeStatus::Match);
  CHECK(result.sensor == Sensor::Hi846);
  data.front_hi846 = 0x10846;
  CHECK(decodeHud(Position::Front, data, &result) == ProbeStatus::InvalidInput);
  data.front_hi846 = -1;
  data.front_s5k4h7 = 0x487b0103;
  CHECK(decodeHud(Position::Front, data, &result) == ProbeStatus::Match);
  CHECK(result.sensor == Sensor::S5k4h7);
  data.rear_ov13b10 = 0x560d42;
  data.rear_s5k3l6 = -1;
  CHECK(decodeHud(Position::Rear, data, &result) == ProbeStatus::Match);
  data.rear_s5k3l6 = -2;
  CHECK(decodeHud(Position::Rear, data, &result) == ProbeStatus::ReadError);
  CHECK(result.sensor == Sensor::Ov13b10);
  data.rear_ov13b10 = -1;
  data.rear_s5k3l6 = 0x30c61234;
  CHECK(decodeHud(Position::Rear, data, &result) == ProbeStatus::Match);
  CHECK(result.sensor == Sensor::S5k3l6);
  data.rear_ov13b10 = -3;
  CHECK(decodeHud(Position::Rear, data, &result) == ProbeStatus::ReadError);
  static int32_t producerFront = 0;
  HudStatsReader reader = [](int *st, uint32_t *, uint32_t *, uint32_t *,
                             uint32_t *, int32_t *fhi, int32_t *, int32_t *,
                             int32_t *, int32_t *, int32_t *, uint32_t *) {
    *st = 9;
    *fhi = producerFront;
  };
  producerFront = 0x0846;
  HudStats captured{};
  snapshotHudStats(reader, &captured);
  producerFront = 0x1234;
  Detection d{};
  CHECK(decodeHud(Position::Front, captured, &d) == ProbeStatus::Match);
  CHECK(d.sensor == Sensor::Hi846);
}

int main() {
  test_explicit_cci_failures();
  test_route_and_width_rejections();
  test_dual_response_is_conflict();
  test_finished_probe_and_copy();
  if (failures) return 1;
  std::puts("DCCI adversarial tests passed");
  return 0;
}
