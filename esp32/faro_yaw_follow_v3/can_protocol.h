#pragma once

#include <math.h>
#include <stdint.h>

namespace motor_protocol {

inline bool encode_position(uint8_t command, double degrees, int speed,
                            uint8_t data[8]) {
  if (!isfinite(degrees) || speed < 1 || speed > 720) return false;
  const double scaled = round(degrees * 100.0);
  if (scaled < INT32_MIN || scaled > INT32_MAX) return false;
  const uint32_t angle = static_cast<uint32_t>(static_cast<int32_t>(scaled));
  data[0] = command;
  data[1] = 0;
  data[2] = static_cast<uint8_t>(speed);
  data[3] = static_cast<uint8_t>(speed >> 8);
  for (unsigned i = 0; i < 4; ++i) data[i + 4] = angle >> (8 * i);
  return true;
}

inline int64_t decode_position(const uint8_t data[8]) {
  uint64_t raw = 0;
  for (unsigned i = 1; i < 8; ++i) raw |= uint64_t(data[i]) << (8 * (i - 1));
  return (raw & (UINT64_C(1) << 55))
             ? static_cast<int64_t>(raw) - (INT64_C(1) << 56)
             : static_cast<int64_t>(raw);
}

// A due position poll and a target alternate; neither waits for the other's RX.
inline bool choose_position_poll(bool target_pending, bool position_due,
                                 bool last_was_target) {
  return position_due && (!target_pending || last_was_target);
}

}  // namespace motor_protocol
