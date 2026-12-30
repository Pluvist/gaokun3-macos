// SPDX-License-Identifier: BSD-2-Clause-Patent
#include "../board/gaokun3/native/Camera/CameraSensor.h"

#include <cstdio>

using namespace gkcam;
static int failures = 0;
#define CHECK(x) do { if (!(x)) { std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #x); ++failures; } } while (0)

static void test_catalogue() {
  const ProbePlan front = probePlan(Position::Front);
  const ProbePlan rear = probePlan(Position::Rear);
  CHECK(front.count == 2 && rear.count == 2);
  CHECK(positionIndex(Position::Front) == 0 && positionIndex(Position::Rear) == 1);
  CHECK(androidCameraId(Position::Rear) == 0 && androidCameraId(Position::Front) == 1);
  const Position invalid = static_cast<Position>(9);
  CHECK(probePlan(invalid).count == 0);
  CHECK(positionIndex(invalid) == 0xff && androidCameraId(invalid) == 0xff);
  CHECK(front.candidates[0].address == 0x20 && front.candidates[1].address == 0x2d);
  CHECK(rear.candidates[0].address == 0x36 && rear.candidates[1].address == 0x10);
  CHECK(sensorFromAlias("hynix,hi846") == Sensor::Hi846);
  CHECK(sensorFromAlias("samsung,s5k3l6") == Sensor::S5k3l6);
  CHECK(sensorFromAlias("unlisted") == Sensor::None);
  CHECK(modeAt(Sensor::Hi846, 2)->width == 3264);
  CHECK(modeAt(Sensor::Hi846, 3) == nullptr);
  CHECK(modeAt(Sensor::None, 0) == nullptr);
  CHECK(identityFor(Sensor::Ov13b10)->mode_count == 6);
  CHECK(identityFor(Sensor::S5k3l6)->modes[3].max_fps == 60);
  CHECK(identityFor(Sensor::Hi846)->mounted_rotation_ccw == 0);
  CHECK(identityFor(Sensor::Ov13b10)->mounted_rotation_ccw == 180);
  CHECK(identityFor(Sensor::S5k3l6)->android_sensor_orientation == 0);
}

static void test_match() {
  Detection d{};
  const uint8_t hi[] = {0x46, 0x08};
  CciSample hs{2, 1, 0x20, 0x0f16, 2, hi, 0};
  CHECK(decodeProbe(probePlan(Position::Front), &hs, 1, &d) == ProbeStatus::Match);
  CHECK(d.sensor == Sensor::Hi846 && d.id_value == 0x0846);

  const uint8_t s4[] = {0x48, 0x7b, 0x00, 0x00};
  CciSample s4s{2, 1, 0x2d, 0x0000, 4, s4, 0};
  CHECK(decodeProbe(probePlan(Position::Front), &s4s, 1, &d) == ProbeStatus::Match);
  CHECK(d.sensor == Sensor::S5k4h7);
  const uint8_t s4_linux[] = {0x48, 0x7b};
  CciSample s4ls{2, 1, 0x2d, 0x0000, 2, s4_linux, 0};
  CHECK(decodeProbe(probePlan(Position::Front), &s4ls, 1, &d) == ProbeStatus::Match);

  const uint8_t ov[] = {0x56, 0x0d, 0x42};
  CciSample os{1, 0, 0x36, 0x300a, 3, ov, 0};
  CHECK(decodeProbe(probePlan(Position::Rear), &os, 1, &d) == ProbeStatus::Match);
  CHECK(d.sensor == Sensor::Ov13b10 && d.position == Position::Rear);

  const uint8_t s3[] = {0x30, 0xc6, 0x00, 0x00};
  CciSample s3s{1, 0, 0x10, 0x0000, 4, s3, 0};
  CHECK(decodeProbe(probePlan(Position::Rear), &s3s, 1, &d) == ProbeStatus::Match);
  CHECK(d.sensor == Sensor::S5k3l6);
  const uint8_t s3_linux[] = {0x30, 0xc6};
  CciSample s3ls{1, 0, 0x10, 0x0000, 2, s3_linux, 0};
  CHECK(decodeProbe(probePlan(Position::Rear), &s3ls, 1, &d) == ProbeStatus::Match);
}

static void test_rejections() {
  Detection d{};
  const uint8_t id[] = {0x46, 0x08};
  CciSample wrong{1, 0, 0x20, 0x0f16, 2, id, 0};
  CHECK(decodeProbe(probePlan(Position::Front), &wrong, 1, &d) == ProbeStatus::WrongRoute);

  CciSample error{2, 1, 0x20, 0x0f16, 2, id, -5};
  CHECK(decodeProbe(probePlan(Position::Front), &error, 1, &d) == ProbeStatus::ReadError);

  const uint8_t bad[] = {0x00, 0x00};
  CciSample no_match{2, 1, 0x20, 0x0f16, 2, bad, 0};
  CHECK(decodeProbe(probePlan(Position::Front), &no_match, 1, &d) == ProbeStatus::NoMatch);
  CHECK(decodeProbe(probePlan(Position::Rear), nullptr, 0, &d) == ProbeStatus::MissingResponse);

  const uint8_t wrong_endian[] = {0x08, 0x46};
  CciSample endian{2, 1, 0x20, 0x0f16, 2, wrong_endian, 0};
  CHECK(decodeProbe(probePlan(Position::Front), &endian, 1, &d) == ProbeStatus::NoMatch);

  const uint8_t s4[] = {0x48, 0x7b, 0x00, 0x00};
  CciSample both[] = {
      {2, 1, 0x20, 0x0f16, 2, id, 0},
      {2, 1, 0x2d, 0x0000, 4, s4, 0}};
  CHECK(decodeProbe(probePlan(Position::Front), both, 2, &d) == ProbeStatus::Conflict);
  CHECK(decodeProbe(probePlan(Position::Front), nullptr, 1, &d) == ProbeStatus::InvalidInput);
  CciSample short_read{2, 1, 0x20, 0x0f16, 1, id, 0};
  CHECK(decodeProbe(probePlan(Position::Front), &short_read, 1, &d) == ProbeStatus::InvalidInput);
}

int main() {
  test_catalogue();
  test_match();
  test_rejections();
  if (failures) return 1;
  std::puts("CameraSensor tests passed");
  return 0;
}
