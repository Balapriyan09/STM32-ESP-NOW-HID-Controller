// radio_ops.h - lifecycle interface shared by the two wireless outputs (BLE HID gamepad, ESP-NOW RC link).
// The ConnectionManager (mode manager) drives exactly ONE RadioOps at a time; the inactive one is never
// started, polled or touched. No Arduino dependency: implementations live in ble_gamepad.cpp / espnow_link.cpp.
#pragma once
#include <stdint.h>

enum class BleStart : uint8_t { IDLE = 0, PENDING, READY, FAILED_INIT, FAILED_ADV };
// Generic name for the same enum (the ESP-NOW side uses FAILED_INIT; FAILED_ADV = "no link attempt possible").
using StartState = BleStart;

struct RadioOps {
  virtual ~RadioOps() {}
  virtual bool start() = 0;               // BEGIN the start-up, non-blocking. false = could not even begin
  virtual StartState startState() = 0;    // poll while STARTING: READY only after the stack is VERIFIED up
  virtual void stop() = 0;                // BEGIN the stop (non-blocking where the stack allows)
  virtual bool stopped() = 0;             // verified: nothing connected, nothing advertising / scanning / transmitting
  virtual bool connected() = 0;           // BLE: host connected.   ESP-NOW: receiver paired and linked
  virtual bool advertising() = 0;         // BLE: advertising.      ESP-NOW: searching for the receiver (pairing)
  virtual void ensureAdvertising() = 0;   // BLE: (re)start advertising.  ESP-NOW: no-op
  virtual void resetReport() = 0;         // forget transient output state (buttons / axes / channels)
};
