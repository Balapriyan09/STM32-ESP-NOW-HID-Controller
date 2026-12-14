#include "rc_mapper.h"

namespace rcmap {

static int32_t clampI(int32_t v, int32_t lo, int32_t hi) { return v < lo ? lo : (v > hi ? hi : v); }

uint16_t axisToUs(int16_t v) { return (uint16_t)(US_MID + clampI(v, -1000, 1000) / 2); }
uint16_t auxToUs(int16_t v)  { return (uint16_t)(US_MIN + clampI(v, 0, 1000)); }
static uint16_t swToUs(uint8_t sw, uint8_t bit) { return ((sw >> bit) & 1u) ? US_MAX : US_MIN; }

void map(const btp::RcState &s, uint8_t auxMap, uint16_t out[CHANNELS]) {
#if ESPNOW_STICK_LAYOUT == 1
  // Physical stick -> STM32 field (observed): left Y = pitch, left X = throttle, right X = yaw, right Y = roll.
  auto sg = [](int16_t v, int rev) -> int16_t { return (int16_t)(rev ? -v : v); };
  const int16_t pitchV = sg(s.pitch, ESPNOW_REV_PITCH);        // left Y   -> ch1 pitch
  const int16_t rollV  = sg(s.yaw, ESPNOW_REV_ROLL);           // right X  -> ch0 roll
  const int16_t yawV   = sg(s.throttle, ESPNOW_REV_YAW);       // left X   -> ch3 yaw
  const int16_t thrSt  = sg(s.roll, ESPNOW_REV_THROTTLE_STICK);// right Y  -> ch2 throttle stick
#if ESPNOW_HYBRID_THROTTLE
  const int32_t thr = clampI(clampI(s.aux1, 0, 1000) * 2 - 1000 + (thrSt * ESPNOW_THROTTLE_STICK_GAIN_PCT) / 100, -1000, 1000);
#else
  const int32_t thr = thrSt;
#endif
  out[0] = axisToUs(rollV);           // ch0 roll
  out[1] = axisToUs(pitchV);          // ch1 pitch
  out[2] = axisToUs((int16_t)thr);    // ch2 throttle (stick + AUX1 pot)
  out[3] = axisToUs(yawV);            // ch3 yaw
#else
  out[0] = axisToUs(s.pitch);
  out[1] = axisToUs(s.roll);
  out[2] = axisToUs(s.throttle);
  out[3] = axisToUs(s.yaw);
#endif
  for (uint8_t i = 0; i < 4; ++i)
    if ((ESPNOW_INVERT_MASK >> i) & 1u) out[i] = (uint16_t)(US_MIN + US_MAX - out[i]);

#if ESPNOW_BUTTONS_ON_ALL_AUX_MAPS
  (void)auxMap;   // the STM32 menu's AUX map choice must not silently override the L1/L2/R1/R2 assignment
  out[4] = swToUs(s.switches, ESPNOW_AUX_BIT_CH4); out[5] = swToUs(s.switches, ESPNOW_AUX_BIT_CH5);
  out[6] = swToUs(s.switches, ESPNOW_AUX_BIT_CH6); out[7] = swToUs(s.switches, ESPNOW_AUX_BIT_CH7);
#else
  switch (auxMap) {
    case AUX_SW5_8:
      for (uint8_t i = 0; i < 4; ++i) out[4 + i] = swToUs(s.switches, (uint8_t)(4 + i));
      break;
    case AUX_POT_SW:
      out[4] = auxToUs(s.aux1); out[5] = auxToUs(s.aux2);
      out[6] = swToUs(s.switches, 0); out[7] = swToUs(s.switches, 1);
      break;
    case AUX_SW1_4:
    default:
      out[4] = swToUs(s.switches, ESPNOW_AUX_BIT_CH4); out[5] = swToUs(s.switches, ESPNOW_AUX_BIT_CH5);
      out[6] = swToUs(s.switches, ESPNOW_AUX_BIT_CH6); out[7] = swToUs(s.switches, ESPNOW_AUX_BIT_CH7);
      break;
  }
#endif
}

void safeFrame(uint16_t out[CHANNELS]) {
  for (uint8_t i = 0; i < CHANNELS; ++i) out[i] = US_MID;
#if ESPNOW_STICK_LAYOUT == 1
  out[2] = (uint16_t)ESPNOW_SAFE_THROTTLE_US;               // ch2 = throttle (receiver AETR order)
#else
  out[2] = (uint16_t)ESPNOW_SAFE_THROTTLE_US;               // ch2 = throttle (tx.cpp order)
#endif
  for (uint8_t i = 4; i < CHANNELS; ++i) out[i] = US_MIN;   // AUX low = disarm
}

}  // namespace rcmap
