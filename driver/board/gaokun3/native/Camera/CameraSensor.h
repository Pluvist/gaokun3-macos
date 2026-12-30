// SPDX-License-Identifier: BSD-2-Clause-Patent
#ifndef GKCAM_CAMERA_SENSOR_H
#define GKCAM_CAMERA_SENSOR_H

#include <stdint.h>
#include <stddef.h>

namespace gkcam {

enum class Sensor : uint8_t { None, Hi846, S5k4h7, Ov13b10, S5k3l6 };
enum class Position : uint8_t { Front, Rear };
enum class ByteOrder : uint8_t { Big, Little };
enum class ProbeStatus : uint8_t {
  Match, NoMatch, MissingResponse, WrongRoute, Conflict, ReadError, InvalidInput
};

struct Mode {
  uint16_t width;
  uint16_t height;
  uint16_t max_fps;
  uint8_t lanes;
  uint32_t link_frequency_hz; // 0 means the cited source does not pin one here.
};

struct CciIdentity {
  Sensor sensor;
  Position position;
  uint8_t controller; // CCI1 or CCI2, as named by the platform detector.
  uint8_t master;     // CCI I2C master on that controller.
  uint8_t address;    // 7-bit CCI address.
  uint16_t id_register;
  uint8_t platform_bytes;
  uint8_t id_bytes;
  ByteOrder byte_order;
  uint32_t id_value;
  uint16_t mounted_rotation_ccw;    // device-tree rotation, front 0 / rear 180
  uint16_t android_sensor_orientation; // final HAL value after supported rear flip
  const char *canonical;
  const char *linux_compatible;
  const Mode *modes;
  size_t mode_count;
};

struct CciSample {
  uint8_t controller;
  uint8_t master;
  uint8_t address;
  uint16_t id_register;
  uint8_t byte_count;
  const uint8_t *bytes;
  int32_t error; // Platform read status. Zero is the only successful value.
};

struct ProbePlan {
  Position position;
  const CciIdentity *candidates;
  size_t count;
};

struct Detection {
  Sensor sensor;
  Position position;
  uint32_t id_value;
};

inline constexpr Mode kHi846Modes[] = {
    {1632, 1224, 30, 4, 0}, {3264, 1836, 30, 4, 0}, {3264, 2448, 30, 4, 0}};
inline constexpr Mode kS5k4h7Modes[] = {
    {3264, 2448, 30, 4, 350000000},
    {3264, 1836, 30, 4, 350000000},
    {1632, 1224, 30, 4, 350000000}};
inline constexpr Mode kOv13b10Modes[] = {
    {4208, 3120, 30, 4, 0}, {4160, 3120, 30, 4, 0},
    {4160, 2340, 30, 4, 0}, {2104, 1560, 60, 4, 0},
    {2080, 1170, 60, 4, 0}, {1364, 768, 120, 4, 0}};
inline constexpr Mode kS5k3l6Modes[] = {
    {4160, 3120, 30, 4, 600000000},
    {4160, 2336, 30, 4, 600000000},
    {2080, 1560, 60, 4, 284000000},
    {1920, 1080, 60, 4, 260000000}};

// CCI routes and ID widths/values are taken from the detector and Linux sensor drivers.
inline constexpr CciIdentity kFrontCandidates[] = {
    {Sensor::Hi846, Position::Front, 2, 1, 0x20, 0x0f16, 2, 2,
     ByteOrder::Little, 0x0846, 0, 0, "hi846", "hynix,hi846", kHi846Modes, 3},
    {Sensor::S5k4h7, Position::Front, 2, 1, 0x2d, 0x0000, 4, 2,
     ByteOrder::Big, 0x487b, 0, 0, "s5k4h7", "samsung,s5k4h7", kS5k4h7Modes, 3}};
inline constexpr CciIdentity kRearCandidates[] = {
    {Sensor::Ov13b10, Position::Rear, 1, 0, 0x36, 0x300a, 3, 3,
     ByteOrder::Big, 0x560d42, 180, 0, "ov13b10", "ovti,ov13b10", kOv13b10Modes, 6},
    {Sensor::S5k3l6, Position::Rear, 1, 0, 0x10, 0x0000, 4, 2,
     ByteOrder::Big, 0x30c6, 180, 0, "s5k3l6", "samsung,s5k3l6", kS5k3l6Modes, 4}};

inline constexpr ProbePlan probePlan(Position p) {
  if (p == Position::Front) return ProbePlan{p, kFrontCandidates, 2};
  if (p == Position::Rear) return ProbePlan{p, kRearCandidates, 2};
  return ProbePlan{p, nullptr, 0};
}

// Position-array order is front=0/rear=1. Android's fixed provider IDs are rear=0/front=1.
inline constexpr uint8_t positionIndex(Position p) {
  return p == Position::Front ? 0 : (p == Position::Rear ? 1 : 0xff);
}
inline constexpr uint8_t androidCameraId(Position p) {
  return p == Position::Rear ? 0 : (p == Position::Front ? 1 : 0xff);
}

inline constexpr const CciIdentity *identityFor(Sensor s) {
  for (const CciIdentity &c : kFrontCandidates)
    if (c.sensor == s) return &c;
  for (const CciIdentity &c : kRearCandidates)
    if (c.sensor == s) return &c;
  return nullptr;
}

inline constexpr const Mode *modeAt(Sensor s, size_t index) {
  const CciIdentity *c = identityFor(s);
  return c && index < c->mode_count ? &c->modes[index] : nullptr;
}

inline constexpr bool textEqual(const char *a, const char *b) {
  if (!a || !b) return false;
  size_t i = 0;
  while (a[i] && b[i] && a[i] == b[i]) ++i;
  return a[i] == b[i];
}

inline constexpr Sensor sensorFromAlias(const char *name) {
  for (const CciIdentity &c : kFrontCandidates)
    if (textEqual(name, c.canonical) || textEqual(name, c.linux_compatible)) return c.sensor;
  for (const CciIdentity &c : kRearCandidates)
    if (textEqual(name, c.canonical) || textEqual(name, c.linux_compatible)) return c.sensor;
  return Sensor::None;
}

inline constexpr uint32_t decodeId(const CciIdentity &c, const uint8_t *bytes) {
  uint32_t value = 0;
  if (c.byte_order == ByteOrder::Big) {
    for (uint8_t i = 0; i < c.id_bytes; ++i) value = (value << 8) | bytes[i];
  } else {
    for (uint8_t i = c.id_bytes; i != 0; --i) value = (value << 8) | bytes[i - 1];
  }
  return value;
}

// Pure validation/decoding. It schedules no power, clock, GPIO, or CCI operation.
inline ProbeStatus decodeProbe(const ProbePlan &plan, const CciSample *samples,
                               size_t sample_count, Detection *out) {
  if (!plan.candidates || plan.count == 0 || !out || (sample_count && !samples))
    return ProbeStatus::InvalidInput;
  if (sample_count == 0) return ProbeStatus::MissingResponse;
  size_t matches = 0;
  const CciIdentity *found = nullptr;
  for (size_t i = 0; i < sample_count; ++i) {
    const CciSample &s = samples[i];
    const CciIdentity *candidate = nullptr;
    for (size_t j = 0; j < plan.count; ++j) {
      const CciIdentity &c = plan.candidates[j];
      if (c.controller == s.controller && c.master == s.master &&
          c.address == s.address && c.id_register == s.id_register) {
        candidate = &c;
        break;
      }
    }
    if (!candidate) return ProbeStatus::WrongRoute;
    if (s.error != 0) return ProbeStatus::ReadError;
    const bool documented_width = s.byte_count == candidate->platform_bytes ||
                                   s.byte_count == candidate->id_bytes;
    if (!s.bytes || !documented_width ||
        candidate->id_bytes > s.byte_count) return ProbeStatus::InvalidInput;
    if (decodeId(*candidate, s.bytes) == candidate->id_value) {
      found = candidate;
      ++matches;
    }
  }
  if (matches == 0) return ProbeStatus::NoMatch;
  if (matches > 1) return ProbeStatus::Conflict;
  out->sensor = found->sensor;
  out->position = found->position;
  out->id_value = found->id_value;
  return ProbeStatus::Match;
}

} // namespace gkcam
#endif
