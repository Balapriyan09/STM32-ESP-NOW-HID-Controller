// joystick_mapper.h - STM32 axis values (-1000..+1000) -> HID axis values. No Arduino dependency.
#pragma once
#include <stdint.h>
#include "protocol_parser.h"

struct HidReport {
  int16_t x, y, z, rx, ry, rz;   // signed, -32767..+32767, centre 0
  uint16_t buttons;              // bit n = button n+1
  bool operator==(const HidReport &o) const {
    return x == o.x && y == o.y && z == o.z && rx == o.rx && ry == o.ry && rz == o.rz && buttons == o.buttons;
  }
  bool operator!=(const HidReport &o) const { return !(*this == o); }
};

namespace mapper {
// Axis assignment (documented in README):
//   roll -> X, pitch -> Y, throttle -> Z, yaw -> Rz, AUX1 -> Rx, AUX2 -> Ry
int16_t scaleAxis(int32_t v);                        // clamp to +-1000, scale to +-32767
HidReport neutral();                                 // all axes 0, no buttons
HidReport map(const btp::Joystick &j);
}  // namespace mapper
