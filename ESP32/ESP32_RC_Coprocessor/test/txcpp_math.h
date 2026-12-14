// GENERATED from tx.cpp (uploaded tx_1.cpp, identical to tx.cpp): constants, EmaFilter, mapCenteredAxis,
// mapFullRangeThrottle copied verbatim. Do not edit; regenerate from tx.cpp.
#pragma once
#include "Arduino.h"
const int ANALOG_MIN = 0;
const int ANALOG_MAX = 4095;
const int RC_MIN = 1000;
const int RC_MAX = 2000;
const int RC_CENTER = 1500;
const int RC_HALF_SPAN = (RC_MAX - RC_MIN) / 2; // 500 us

// Tuning parameters
const uint32_t SEND_INTERVAL_MS = 20;      // 50 Hz update for smoother feel
const float FILTER_ALPHA = 0.15f;          // 0 < alpha <= 1, lower = smoother 25 tha
const float DEADZONE_FRACTION = 0.05f;     // ±5% stick deadzone around center
const int SWITCH_DEBOUNCE_MS = 120;

class EmaFilter {
public:
  explicit EmaFilter(float a = FILTER_ALPHA) : alpha(a), initialized(false), value(0.0f) {}
  float update(float sample) {
    if (!initialized) {
      value = sample;
      initialized = true;
    } else {
      value = alpha * sample + (1.0f - alpha) * value;
    }
    return value;
  }
private:
  float alpha;
  bool initialized;
  float value;
};


static int mapCenteredAxis(float rawSample, float center, bool invert = false, int trimUs = 0) {
  float offset = rawSample - center;
  float span = (offset >= 0.0f)
                 ? (static_cast<float>(ANALOG_MAX) - center)
                 : (center - static_cast<float>(ANALOG_MIN));
  if (span < 1.0f) span = 1.0f;
  float centered = constrain(offset / span, -1.0f, 1.0f);
  if (invert) centered = -centered;

  if (fabsf(centered) < DEADZONE_FRACTION) {
    centered = 0.0f;
  } else {
    float sign = (centered < 0.0f) ? -1.0f : 1.0f;
    float magnitude = (fabsf(centered) - DEADZONE_FRACTION) / (1.0f - DEADZONE_FRACTION);
    centered = sign * constrain(magnitude, 0.0f, 1.0f);
  }

  int rcValue = RC_CENTER + static_cast<int>(centered * RC_HALF_SPAN) + trimUs;
  return constrain(rcValue, RC_MIN, RC_MAX);
}


static int mapFullRangeThrottle(float rawSample, bool invert = false) {
  float span = static_cast<float>(ANALOG_MAX - ANALOG_MIN);
  float normalized = (rawSample - ANALOG_MIN) / span;
  normalized = constrain(normalized, 0.0f, 1.0f);
  if (invert) normalized = 1.0f - normalized;
  int rcValue = RC_MIN + static_cast<int>(normalized * (RC_MAX - RC_MIN));
  return constrain(rcValue, RC_MIN, RC_MAX);
}

