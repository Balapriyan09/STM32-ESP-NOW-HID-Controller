#include "joystick_mapper.h"

namespace mapper {

int16_t scaleAxis(int32_t v) {
  int32_t c = v < -1000 ? -1000 : (v > 1000 ? 1000 : v);
  return (int16_t)((c * 32767) / 1000);
}

HidReport neutral() { return HidReport{0, 0, 0, 0, 0, 0, 0}; }

namespace {
// Four extra AUX inputs (v5). The STM32 must set these bits in the 16-bit button bitmap of JOYSTICK_STATE.
// Bits 0..11 are the existing 12 buttons, so the new ones use the free bits 12..15.
// If your STM32 firmware uses different bit positions, change ONLY these four constants.
constexpr uint8_t SRC_BIT_PC14 = 12;   // STM32 pin PC14
constexpr uint8_t SRC_BIT_PC15 = 13;   // STM32 pin PC15
constexpr uint8_t SRC_BIT_BT11 = 14;   // Bluetooth button ID 11
constexpr uint8_t SRC_BIT_PB5  = 15;   // STM32 pin PB5

// STM32 BtMap_PadButtons() bitmap positions (bit n = source HID button n+1):
//   bit 0=matrix 0, bit 1=matrix 3, bit 2=matrix 9, bit 3=matrix 6,
//   bit 4=matrix 7, bit 5=matrix 11, bit 6=logical 140, bit 7=matrix 2,
//   bit 8=logical 141, bit 9=matrix 1, bit 10=matrix 4, bit 11=logical 143.
// The ESP32 exposes these as PlayStation-positioned generic HID buttons, not as a D-pad.
uint16_t mapPlayStationButtons(uint16_t source) {
  uint16_t out = 0;
  // Face-button mapping corrected against the user's observed host labels:
  // matrix 0 (Square) was showing as Cross -> send HID button 2 (Square).
  // matrix 7 (Circle) was showing as Square -> send HID button 3 (Circle).
  // matrix 9 (Cross) was showing as Circle -> send HID button 1 (Cross).
  // matrix 3 (Triangle) was already correct -> keep HID button 4.
  if (source & (1u << 2))  out |= (1u << 1);  // matrix 0 -> Square
  if (source & (1u << 4))  out |= (1u << 0);  // matrix 7 -> Circle
  
  if (source & (1u << 0))  out |= (1u << 2);  // matrix 9 -> Cross
  if (source & (1u << 1))  out |= (1u << 3);  // matrix 3 -> Triangle

  // Shoulder / trigger buttons. L2/R2 are intentionally swapped from the previous profile.
  if (source & (1u << 7))  out |= (1u << 4);  // matrix 2 -> L1
  if (source & (1u << 5))  out |= (1u << 5);  // matrix 11 -> R1
  if (source & (1u << 6))  out |= (1u << 6);  // logical 140 -> L2
  if (source & (1u << 8))  out |= (1u << 7);  // logical 141 -> R2

  // Four additional physical buttons: matrix IDs 1, 4, 6 and GPIO logical ID 143.
  if (source & (1u << 9))  out |= (1u << 8);  // matrix 1 -> Extra 1
  if (source & (1u << 10)) out |= (1u << 9);  // matrix 4 -> Extra 2
  if (source & (1u << 3))  out |= (1u << 10); // matrix 6 -> Extra 3
  if (source & (1u << 11)) out |= (1u << 11); // logical 143 -> Extra 4

  // PC14, PC15 -> new HID buttons 13, 14 (bits 12..13 of the report).
  if (source & (1u << SRC_BIT_PC14)) out |= (1u << 12);  // PC14 -> HID button 13 (AUX A)
  if (source & (1u << SRC_BIT_PC15)) out |= (1u << 13);  // PC15 -> HID button 14 (AUX B)
  // BT ID 11 and PB5 do not get new buttons: they are sent as L1 and R1 (ORed in, existing L1/R1 sources still work).
  if (source & (1u << SRC_BIT_BT11)) out |= (1u << 4);   // BT ID 11 -> L1 (HID button 5)
  if (source & (1u << SRC_BIT_PB5))  out |= (1u << 5);   // PB5 -> R1 (HID button 6)
  return out;
}
}  // namespace

HidReport map(const btp::Joystick &j) {
  if (j.flags & btp::JOYF_INPUT_INVALID) return neutral();     // STM32 says its inputs are not trustworthy
  HidReport r;

  // STM32 sends {old-left-X, old-left-Y, old-right-X, old-right-Y, AUX1, AUX2}.
  // Requested PlayStation stick layout:
  //   new-left  X = -old-right-Y,  Y = +old-right-X
  //   new-right X = -old-left-X,   Y = +old-left-Y
  // BLE HID uses X/Y for the left stick and Z/Rz for the right stick.
  r.x  = scaleAxis(-static_cast<int32_t>(j.axis[3]));
  r.y  = scaleAxis( static_cast<int32_t>(j.axis[2]));
  r.z  = scaleAxis(-static_cast<int32_t>(j.axis[0]));
  r.rz = scaleAxis( static_cast<int32_t>(j.axis[1]));
  r.rx = scaleAxis(j.axis[4]);   // AUX1 unchanged
  r.ry = scaleAxis(j.axis[5]);   // AUX2 unchanged
  r.buttons = mapPlayStationButtons(j.buttons);
  return r;
}

}  // namespace mapper
