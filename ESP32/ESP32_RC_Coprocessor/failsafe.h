// failsafe.h - timing and safety constants of the ESP32 side. Header only.
#pragma once
#include <stdint.h>

namespace failsafe {
constexpr uint32_t UART_STALE_MS      = 100;   // no valid JOYSTICK_STATE this long -> BLE: neutral axes, no buttons
constexpr uint32_t UART_SHUTDOWN_MS   = 3000;  // no valid frame of ANY kind this long -> session stopped, back to IDLE
constexpr uint32_t HID_MIN_INTERVAL_MS = 8;    // BLE: at most one report per connection interval (7.5 ms link -> 8 ms). Sending faster than the link
                                               // can drain only fills the controller queue (stale reports = added latency) and can drop the newest.
constexpr uint32_t HID_MIN_INTERVAL_SAFE_MS = 15; // same for the 15 ms link option
constexpr uint32_t HID_REFRESH_MS     = 100;   // BLE: re-send the current state at least this often while connected, so a notification that the
                                               // stack dropped (mbuf exhaustion) can never leave a stuck button / deflected axis on the host
constexpr uint32_t HEARTBEAT_MS       = 500;   // ESP32 -> STM32 while ACTIVE
constexpr uint32_t BAD_STATE_REPORT_MS = 1000; // rate limit for ERROR(BAD_STATE) replies
constexpr uint32_t BLE_START_TIMEOUT_MS = 2000; // stack + HID service + advertising must be verified within this
                                                // (must stay below the STM32's OM_ENTER_TIMEOUT_MS = 2500)
constexpr uint32_t ESPNOW_START_TIMEOUT_MS = 1500; // Wi-Fi + ESP-NOW verified up within this (same STM32 limit applies)
constexpr uint32_t BLE_STOP_TIMEOUT_MS  = 1000; // stop must be verified within this, else STOP_FAILED is reported
constexpr uint32_t ADV_RETRY_MS        = 500;   // advertising restart attempts while no host is connected
constexpr uint32_t QUIESCE_PERIOD_MS   = 250;   // ESP-NOW session: how often BLE is checked to be silent
constexpr uint8_t  FW_VERSION          = 0x13;  // 1.3 (v5: merged ESP-NOW + BLE options; BLE path unchanged)

// ESP-NOW stale-data window = 10 missed STM32 frames, clamped to 50..100 ms:
//   200 Hz -> 50 ms, 100 Hz -> 100 ms, 50 Hz -> 100 ms. Never replays old data; the action is the STM32 policy.
constexpr uint32_t ESPNOW_STALE_MIN_MS = 50, ESPNOW_STALE_MAX_MS = 100;
constexpr uint32_t espnowStaleMs(uint8_t hz) {
  return (hz == 0) ? ESPNOW_STALE_MAX_MS
       : (10000u / hz < ESPNOW_STALE_MIN_MS) ? ESPNOW_STALE_MIN_MS
       : (10000u / hz > ESPNOW_STALE_MAX_MS) ? ESPNOW_STALE_MAX_MS : 10000u / hz;
}
constexpr uint32_t espnowPeriodMs(uint8_t hz) { return hz == 0 ? 20u : 1000u / hz; }
}  // namespace failsafe
