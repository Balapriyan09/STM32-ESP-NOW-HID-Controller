// rc_mapper.h - STM32 Control_State (RC_CHANNELS frame) -> 8 RC channels in microseconds for the
// EspNowRcLink transmitter. Pure, no Arduino dependency (host-testable).
//
// Channel order, ESPNOW_STICK_LAYOUT 1 (default, rev. 4):  ch0 = throttle, ch1 = pitch, ch2 = roll, ch3 = yaw,
// ch4..ch7 = AUX (L1, L2, R1, R2 in the default AUX map).  ESPNOW_STICK_LAYOUT 0 keeps the original tx.cpp order
// (ch0 = pitch, ch1 = roll, ch2 = throttle, ch3 = yaw) used by the comparison tests.
// Range 1000..2000 us, centre 1500 (EspNowRcLink::RC_CHANNEL_* contract; its extended 880..2120 range is not used).
#pragma once
#include <stdint.h>
#include "protocol_parser.h"
#include "espnow_config.h"

namespace rcmap {

constexpr uint16_t US_MIN = 1000, US_MID = 1500, US_MAX = 2000;
constexpr uint8_t  CHANNELS = 8;

// AUX channel assignment, chosen in the STM32 ESP-NOW options menu and sent in ENTER_ESPNOW_MODE.
enum AuxMap : uint8_t {
  AUX_SW1_4  = 0,   // ch4..ch7 = SW1..SW4 (1000/2000)        <- same as tx.cpp: four two-position switches (default)
  AUX_SW5_8  = 1,   // ch4..ch7 = SW5..SW8 (1000/2000)
  AUX_POT_SW = 2,   // ch4 = AUX1 pot, ch5 = AUX2 pot (analog), ch6 = SW1, ch7 = SW2
  AUX_MAP_COUNT = 3
};

// ESPNOW_INVERT_MASK (per-channel reversal of ch0..ch3) lives in espnow_config.h.

uint16_t axisToUs(int16_t v);          // -1000..+1000 -> 1000..2000
uint16_t auxToUs(int16_t v);           //     0..1000  -> 1000..2000
void     map(const btp::RcState &s, uint8_t auxMap, uint16_t out[CHANNELS]);
// Failsafe frame: sticks centred, throttle minimum, every AUX low (ESPNOW_SAFE_THROTTLE_US in espnow_config.h).
void     safeFrame(uint16_t out[CHANNELS]);

}  // namespace rcmap
