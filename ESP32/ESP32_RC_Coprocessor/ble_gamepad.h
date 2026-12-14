// ble_gamepad.h - BLE HID gamepad on top of lemmingDev/ESP32-BLE-Gamepad (NimBLE). Arduino target only.
//
// v3: start and stop are VERIFIED, not assumed. The library's begin() returns before the NimBLE stack,
// the HID service and the advertising are actually up (it does that work in its own task), so
// start() only begins the sequence and startState() reports READY only when
//     1. the NimBLE server exists                    (stack initialised)
//     2. the HID service (UUID 0x1812) exists        (HID service created)
//     3. NimBLEAdvertising::isAdvertising() is true  (advertising running; start() is retried, bounded)
// Only NimBLE-Arduino calls that exist in both the 1.4.x and 2.x API lines are used:
//   NimBLEDevice::getServer(), getAdvertising(), NimBLEServer::getServiceByUUID(NimBLEUUID),
//   getPeerDevices(), disconnect(uint16_t), NimBLEAdvertising::start()/stop()/isAdvertising().
// BLE RSSI / connection quality are NOT reported: the library does not expose them.
#pragma once
#include <Arduino.h>
#include "app_config.h"
#include "connection_manager.h"

#if !ENABLE_BLE_GAMEPAD
// ESP-NOW-only build: an inert BLE output. No BLE library is included and no BLE stack is ever started. If the STM32
// asks for Bluetooth mode, start() fails and the manager answers ENTER_BLE_MODE_ACK with RES_BLE_INIT_FAILED
// ("BLE INIT FAILED" on the STM32 display); the STM32 stays in RC mode. Everything else is unchanged.
class BleGamepadOps : public BleOps {
 public:
  bool start() override { return false; }
  BleStart startState() override { return BleStart::IDLE; }
  void stop() override {}
  bool stopped() override { return true; }
  bool connected() override { return false; }
  bool advertising() override { return false; }
  void ensureAdvertising() override {}
  void resetReport() override {}
  void sendReport(const HidReport &) override {}
  uint32_t advFailures = 0, advRestarts = 0;
};
#else

class BleGamepadOps : public BleOps {
 public:
  bool start() override;
  BleStart startState() override;
  void stop() override;
  bool stopped() override;
  bool connected() override;
  bool advertising() override;
  void ensureAdvertising() override;
  void resetReport() override;
  void sendReport(const HidReport &r) override;
  void setOption(uint8_t opt) override;     // v4 menu: 0 = 7.5 ms connection interval (default), 1 = 15 ms
  void quiesce() override;                  // v4: stop stray advertising while ESP-NOW owns the radio
  uint32_t advFailures = 0, advRestarts = 0;
 private:
  bool begun_ = false;
  bool wantAdv_ = false;
  bool starting_ = false;
  bool advCfg_ = false;                     // advertiseOnDisconnect(false) applied to the library-created server
  uint8_t advTries_ = 0;
  uint32_t lastAdvTryMs_ = 0;
  // low-latency link: request a 7.5 ms interval, slave latency 0; try at 250 ms and 1.5 s
  // after connection detection. The central may reject or override the request.
  uint32_t connSinceMs_ = 0;
  uint16_t connInterval_ = 6;               // 1.25 ms units: 6 = 7.5 ms (original, hard-coded value), 12 = 15 ms
  uint8_t tuneTries_ = 0;
  bool connTimerValid_ = false;
  uint16_t lastButtons_ = 0;
  void tuneConnection();
};
#endif  // ENABLE_BLE_GAMEPAD
