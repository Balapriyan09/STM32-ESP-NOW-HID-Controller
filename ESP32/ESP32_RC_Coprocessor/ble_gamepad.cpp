#include "ble_gamepad.h"

#if ENABLE_BLE_GAMEPAD   // compiled only when BLE is enabled in app_config.h (needs NimBLE-Arduino + ESP32-BLE-Gamepad)
#include "failsafe.h"
#include <BleGamepad.h>      // lemmingDev ESP32-BLE-Gamepad (needs NimBLE-Arduino by h2zero)
#include <NimBLEDevice.h>

namespace {
BleGamepad *gp = nullptr;
BleGamepadConfiguration cfg;
constexpr uint8_t  ADV_START_TRIES = 5;     // start() attempts per session before FAILED_ADV
constexpr uint32_t ADV_TRY_GAP_MS  = 150;
}

bool BleGamepadOps::start() {
  wantAdv_ = true;
  starting_ = true;
  advTries_ = 0;
  lastAdvTryMs_ = 0;
  if (!begun_) {
    gp = new BleGamepad(BLE_DEVICE_NAME, "RC Transmitter", 100);
    if (!gp) { starting_ = false; return false; }
    cfg.setControllerType(CONTROLLER_TYPE_GAMEPAD);
    cfg.setAutoReport(false);                         // reports are sent explicitly, only on new data
    cfg.setButtonCount(14);                         // Cross/Circle/Square/Triangle, L1/R1/L2/R2, four extras, PC14, PC15 (BT11 and PB5 are L1/R1)
    cfg.setHatSwitchCount(0);                         // no hat: not needed, keeps the descriptor simple
    cfg.setWhichSpecialButtons(false, false, false, false, false, false, false, false);
    cfg.setWhichAxes(true, true, true, true, true, true, false, false);   // X Y Z Rx Ry Rz
    cfg.setAxesMin(-32767);
    cfg.setAxesMax(32767);
    gp->begin(&cfg);                                  // asynchronous inside the library: verified in startState()
    begun_ = true;
  }
  return true;
}

BleStart BleGamepadOps::startState() {
  if (!starting_) return BleStart::IDLE;
  if (!begun_ || !gp) return BleStart::FAILED_INIT;

  NimBLEServer *srv = NimBLEDevice::getServer();
  if (!srv) return BleStart::PENDING;                                    // 1. stack / server not up yet
  if (!srv->getServiceByUUID(NimBLEUUID((uint16_t)0x1812)))              // 2. HID service not created yet
    return BleStart::PENDING;
  if (!advCfg_) {                                                        // NimBLE restarts advertising by itself after every disconnect
    srv->advertiseOnDisconnect(false);                                   // (default true): that raced with stop() and left BLE advertising in RC/ESP-NOW
    advCfg_ = true;                                                      // mode. Advertising is now only started by this class (start / ensureAdvertising).
  }

  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  if (!adv) return BleStart::FAILED_ADV;
  if (adv->isAdvertising() || gp->isConnected()) {                       // 3. advertising verified
    starting_ = false;
    return BleStart::READY;
  }
  uint32_t now = millis();
  if (advTries_ == 0 || (uint32_t)(now - lastAdvTryMs_) >= ADV_TRY_GAP_MS) {
    if (advTries_ >= ADV_START_TRIES) { starting_ = false; advFailures++; return BleStart::FAILED_ADV; }
    advTries_++;
    lastAdvTryMs_ = now;
    adv->start();                                                        // result is verified by isAdvertising() above
  }
  return BleStart::PENDING;
}

void BleGamepadOps::stop() {
  wantAdv_ = false;
  starting_ = false;
  connSinceMs_ = 0; tuneTries_ = 0; connTimerValid_ = false;
  if (!begun_ || !gp) return;
  NimBLEServer *s = NimBLEDevice::getServer();
  if (s && gp->isConnected()) {
    auto ids = s->getPeerDevices();
    for (auto id : ids) s->disconnect(id);
  }
  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  if (adv && adv->isAdvertising()) adv->stop();
  gp->resetButtons();
  lastButtons_ = 0;
}

// "Stopped" = verified: no host connected and not advertising. The library may restart advertising by
// itself after a disconnect, so a still-running advertisement is stopped again here.
bool BleGamepadOps::stopped() {
  if (!begun_ || !gp) return true;
  if (gp->isConnected()) return false;
  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  if (adv && adv->isAdvertising()) { adv->stop(); return false; }
  return true;
}

bool BleGamepadOps::connected() {
  if (!begun_ || !gp || !gp->isConnected()) {
    connTimerValid_ = false;
    tuneTries_ = 0;
    return false;
  }
  tuneConnection();                         // start connection tuning as soon as the link is detected
  return true;
}

bool BleGamepadOps::advertising() {
  if (!begun_ || !gp) return false;
  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  return adv && adv->isAdvertising();
}

void BleGamepadOps::ensureAdvertising() {
  if (!begun_ || !wantAdv_ || !gp || gp->isConnected()) return;
  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  if (!adv || adv->isAdvertising()) return;
  uint32_t now = millis();
  if ((uint32_t)(now - lastAdvTryMs_) < failsafe::ADV_RETRY_MS) return;   // bounded retry rate
  lastAdvTryMs_ = now;
  if (adv->start()) advRestarts++; else advFailures++;                     // after a host disconnect
}

void BleGamepadOps::resetReport() {
  if (!begun_ || !gp) return;
  connSinceMs_ = 0; tuneTries_ = 0; connTimerValid_ = false; // next connection is tuned again
  lastButtons_ = 0;
  gp->resetButtons();
  gp->setX(0); gp->setY(0); gp->setZ(0);              // no report is sent here: next connection starts neutral
  gp->setRX(0); gp->setRY(0); gp->setRZ(0);
}

void BleGamepadOps::tuneConnection() {
  const uint32_t now = millis();
  if (!connTimerValid_) {
    connSinceMs_ = now;
    connTimerValid_ = true;
  }
  const uint32_t age = now - connSinceMs_;
  // Request the shortest BLE interval after connection stabilises, then retry once in case
  // the central ignored the first request. Values are in 1.25 ms units: 6 = 7.5 ms.
  const uint8_t due = (uint8_t)((age >= 250U) + (age >= 1500U));
  if (tuneTries_ >= due) return;
  NimBLEServer *s = NimBLEDevice::getServer();
  if (!s) return;
  auto ids = s->getPeerDevices();
  if (ids.empty()) return;
  tuneTries_++;
  for (auto id : ids) s->updateConnParams(id, connInterval_, connInterval_, 0, 400);   // default 7.5 ms, latency 0, 4 s supervision
}

void BleGamepadOps::setOption(uint8_t opt) {
  connInterval_ = (opt == 1) ? 12 : 6;
}

// Called a few times a second while ESP-NOW is the active session. The library can restart advertising by itself after a
// host disconnect; a BLE advertisement running next to the Wi-Fi radio would only cost the ESP-NOW link airtime.
void BleGamepadOps::quiesce() {
  if (!begun_ || !gp) return;                    // BLE was never started in this boot: nothing to silence
  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  if (adv && adv->isAdvertising()) adv->stop();
}

void BleGamepadOps::sendReport(const HidReport &r) {
  if (!begun_ || !gp || !gp->isConnected()) return;
  // One setter per axis. setAxes() takes its arguments in the order x, y, z, rZ, rX, rY in the library, so passing
  // (x, y, z, rx, ry, rz) put AUX1 on Rz, AUX2 on Rx and yaw on Ry. The named setters cannot be mixed up.
  gp->setX(r.x);  gp->setY(r.y);  gp->setZ(r.z);      // left stick X,Y ; right stick X (Z)
  gp->setRZ(r.rz);                                    // right stick Y
  gp->setRX(r.rx); gp->setRY(r.ry);                   // AUX1, AUX2 (kept available as analog axes)

  // Touch only button bits that changed since the previous report. The mapper produces
  // exactly 14 buttons; no D-pad hat or unused button positions are exposed.
  const uint16_t buttons = (uint16_t)(r.buttons & 0x3FFFu);
  const uint16_t changed = (uint16_t)(buttons ^ lastButtons_);
  for (uint8_t i = 0; i < 14; ++i) {
    const uint16_t bit = (uint16_t)(1u << i);
    if ((changed & bit) == 0u) continue;
    if (buttons & bit) gp->press(i + 1); else gp->release(i + 1);
  }
  lastButtons_ = buttons;
  gp->sendReport();
}

#endif  // ENABLE_BLE_GAMEPAD
