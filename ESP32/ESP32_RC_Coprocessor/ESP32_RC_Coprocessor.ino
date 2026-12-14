/*
 * ESP32_RC_Coprocessor.ino - wireless coprocessor for the STM32 RC transmitter (Arduino IDE sketch).
 *
 * The ESP32 never reads sticks or buttons. It receives framed control state from the STM32 over UART2 and
 * turns it into ESP-NOW RC packets (ENTER_ESPNOW_MODE, same EspNowRcLink protocol as the original tx.cpp transmitter)
 * or, if enabled in app_config.h, BLE HID gamepad reports (ENTER_BLE_MODE). Both radios stay OFF until the STM32 asks;
 * only one runs at a time. The running session stops on EXIT_BLE_MODE (generic exit) or after UART_SHUTDOWN_MS of silence.
 *
 *   Board:   Tools > Board > "ESP32 Dev Module" (or "WEMOS LOLIN32"), esp32 core by Espressif 2.0.17 (see README_ARDUINO.md)
 *   Libs:    WifiEspNow (Library Manager) + espnow-rclink v0.1.1 (ZIP)   [+ NimBLE-Arduino, ESP32-BLE-Gamepad if BLE is on]
 *   Wiring:  ESP32 GPIO16 <- STM32 PB6,  ESP32 GPIO17 -> STM32 PB7,  GND-GND,  3.3 V logic, 921600 baud  (app_config.h)
 *   Serial monitor (USB, 115200) prints status twice a second; it is a different UART from the STM32 link.
 *   Tools > Core Debug Level should be "None" (the PlatformIO build used CORE_DEBUG_LEVEL=0).
 *   ESP-NOW debug line (5 Hz, ESPNOW_DEBUG_CHANNELS in espnow_config.h): the 8 channels handed to the radio plus link
 *   diagnostics (PAIR_REQ heard / PAIR_RES sent / RC_DATA sent), see README_ARDUINO.md "Bring-up checks".
 */
#include <Arduino.h>
#include "app_config.h"
#include "protocol_parser.h"
#include "connection_manager.h"
#include "uart_receiver.h"
#include "ble_gamepad.h"
#include "espnow_link.h"
#include "failsafe.h"
#include "espnow_config.h"

// BLE and ESP-NOW objects are only constructed here; neither radio is started until the STM32 requests that session.
static UartReceiver   stm;
static BleGamepadOps  ble;
static EspNowLink     espnow;
static ConnectionManager mgr(ble, stm, &espnow);

// Status output must never stall the real-time path: a blocking Serial.printf of ~200 characters at 115200 baud can
// hold the loop for ~20 ms. Each line is formatted into a buffer and written ONLY if the UART TX buffer has room
// (otherwise it is skipped and the next tick tries again). Two short lines, alternating every 500 ms.
static void emitLine(const char *s, int n) {
  if (n > 0 && Serial.availableForWrite() >= n) Serial.write((const uint8_t *)s, (size_t)n);
}

static void statusLine(uint32_t now) {
  static uint32_t t0;
  static bool second;
  if (now - t0 < 500) return;
  t0 = now;
  char buf[300];
  if (!second) {
    static const char *const names[] = {"IDLE", "STARTING", "ACTIVE", "STOPPING"};
    static const char *const kinds[] = {"-", "BLE", "ESPNOW"};
    int n = snprintf(buf, sizeof(buf),
                     "state=%s kind=%s flags=0x%02X ok=%lu drop=%lu out=%lu fs=%lu crc=%lu skip=%lu utxdrop=%lu "
                     "disc=%lu sfail=%lu xfail=%lu\n",
                     names[mgr.state() % 4], kinds[(uint8_t)mgr.kind() % 3], mgr.espFlags(now),
                     (unsigned long)mgr.joystickAccepted, (unsigned long)mgr.joystickDropped,
                     (unsigned long)mgr.reportsSent, (unsigned long)mgr.failsafeEntries,
                     (unsigned long)stm.parser().crcErrors, (unsigned long)stm.parser().bytesSkipped,
                     (unsigned long)stm.txDropped, (unsigned long)mgr.bleDisconnects,
                     (unsigned long)mgr.startFailures, (unsigned long)mgr.stopFailures);
    emitLine(buf, n);
  } else {
    // ESP-NOW instrumentation, device-measured with micros(). age = UART frame parsed -> hand-off done (ESP32 only).
    const EspNowLink &e = espnow;
    int n = snprintf(buf, sizeof(buf),
                     " espnow hz=%u fs=%u tx=%lu coal=%lu safe=%lu age_us=%lu/%lu/%lu cost_us=%lu/%lu/%lu gap_us=%lu/%lu/%lu heap=%u/%u\n",
                     (unsigned)mgr.espHz(), (unsigned)mgr.espFsPolicy(), (unsigned long)mgr.reportsSent,
                     (unsigned long)mgr.espCoalesced, (unsigned long)mgr.espSafeTx,
                     (unsigned long)e.age.mn(), (unsigned long)e.age.avg(), (unsigned long)e.age.maxUs,
                     (unsigned long)e.cost.mn(), (unsigned long)e.cost.avg(), (unsigned long)e.cost.maxUs,
                     (unsigned long)e.gap.mn(), (unsigned long)e.gap.avg(), (unsigned long)e.gap.maxUs,
                     (unsigned)ESP.getFreeHeap(), (unsigned)ESP.getMinFreeHeap());
    emitLine(buf, n);
  }
  second = !second;
}

#if ESPNOW_DEBUG_CHANNELS
// 5 Hz while an ESP-NOW session is active: the 8 channel values handed to the radio (us, as the STM32 produced them;
// AUX values on the air are quantised to 5 us) and the counters that show WHERE a link fails:
//   pairReq  = PAIR_REQ beacons of the receiver heard      (0 while searching = the receiver is not beaconing)
//   pairRes  = PAIR_RES answers handed to the radio
//   rc(+n)   = RC_DATA frames handed to the radio, and how many in the last print period
//   alive    = FC_ALIVE keep-alives from the drone (protocol: 1/s, IF the receiver firmware sends them: alive=0 alone proves nothing)
// plus one event line per PAIR_REQ (rate limited to 2/s).
static uint32_t g_dbgMaxUs = 0;   // worst CPU time of one espnowDebug() call since the last printed line (measured on the device)
static void espnowDebug(uint32_t now) {
  static uint32_t tLine = 0, tEvent = 0, tHint = 0, searchSince = 0, prevRc = 0, prevReq = 0;
  EspNowLink::LinkDiag d;
  if (mgr.kind() != OutKind::ESPNOW || mgr.state() != btp::ESP_ACTIVE || !espnow.diag(d)) {
    searchSince = 0; prevRc = 0; prevReq = 0;            // a new session starts with fresh counters
    return;
  }
  if (d.rcSent < prevRc) prevRc = 0;
  if (d.pairReq < prevReq) prevReq = 0;
  char buf[480];

  if (d.pairReq != prevReq && now - tEvent >= 500) {      // receiver beacon heard -> we answered
    tEvent = now; prevReq = d.pairReq;
    int n = snprintf(buf, sizeof(buf),
                     "[espnow] PAIR_REQ heard (total %lu) -> peer %02X:%02X:%02X:%02X:%02X:%02X ch=%u, PAIR_RES sent=%lu fail=%lu\n",
                     (unsigned long)d.pairReq, d.peer[0], d.peer[1], d.peer[2], d.peer[3], d.peer[4], d.peer[5],
                     (unsigned)d.channel, (unsigned long)d.pairRes, (unsigned long)d.sendFail);
    emitLine(buf, n);
  }

  if (d.searching) {
    if (!searchSince) searchSince = now;
    if (d.pairReq == 0 && now - searchSince >= ESPNOW_DEBUG_HINT_MS && now - tHint >= ESPNOW_DEBUG_HINT_MS) {
      tHint = now;
      const unsigned long secs = (unsigned long)((now - searchSince) / 1000);
      int n;
      if (d.rxRaw == 0)
        n = snprintf(buf, sizeof(buf), "[espnow] searching %lus: the radio heard NO ESP-NOW frame at all -> the drone is not beaconing "
                     "(not powered / WiFi-AP mode after 30 s / already paired: power-cycle it AFTER this transmitter is searching) "
                     "or this ESP32 cannot receive (power/brownout, core mismatch)\n", secs);
      else if (d.badLen + d.badSum >= d.rxRaw)
        n = snprintf(buf, sizeof(buf), "[espnow] searching %lus: heard %lu frame(s) but ALL invalid (badLen=%lu badSum=%lu, last type 0x%02X len %u) "
                     "-> protocol mismatch with the drone's firmware\n", secs, (unsigned long)d.rxRaw, (unsigned long)d.badLen,
                     (unsigned long)d.badSum, d.lastType, d.lastLen);
      else
        n = snprintf(buf, sizeof(buf), "[espnow] searching %lus: heard %lu valid frame(s) but none is a PAIR_REQ (last type 0x%02X len %u) "
                     "-> the drone is already linked to another transmitter or in a different mode: power-cycle the drone\n",
                     secs, (unsigned long)d.rxValid, d.lastType, d.lastLen);
      emitLine(buf, n);
    }
  } else {
    searchSince = 0;
  }

  if (now - tLine < ESPNOW_DEBUG_PERIOD_MS) return;
  tLine = now;
  const uint32_t dRc = d.rcSent - prevRc; prevRc = d.rcSent;
  const char *rc = d.searching ? "not sending (searching)"
                 : dRc ? "RC_DATA sending"
                 : mgr.failsafeActive() ? "RC_DATA silent (failsafe STOP)" : "RC_DATA NOT sending";
  int n = snprintf(buf, sizeof(buf),
                   "CH %4u %4u %4u %4u %4u %4u %4u %4u | %s ch=%u | pairReq=%lu pairRes=%lu rc=%lu(+%lu) fail=%lu alive=%lu rx=%lu ring=%lu | %s%s | raw=%lu bad=%lu/%lu last=%02X/%u apFail=%lu err=%d | mask=0x%X fsPol=%u sw=0x%02X auxmap=%u dbg_us=%lu\n",
                   espnow.lastCh[0], espnow.lastCh[1], espnow.lastCh[2], espnow.lastCh[3],
                   espnow.lastCh[4], espnow.lastCh[5], espnow.lastCh[6], espnow.lastCh[7],
                   d.searching ? "SEARCH" : "PAIRED", (unsigned)d.channel,
                   (unsigned long)d.pairReq, (unsigned long)d.pairRes, (unsigned long)d.rcSent, (unsigned long)dRc,
                   (unsigned long)d.sendFail, (unsigned long)d.fcAlive, (unsigned long)d.rxValid, (unsigned long)d.ringFull,
                   rc, mgr.failsafeActive() ? " FAILSAFE" : "",
                   (unsigned long)d.rxRaw, (unsigned long)d.badLen, (unsigned long)d.badSum, d.lastType, d.lastLen,
                   (unsigned long)d.addPeerFail, d.lastErr, (unsigned)ESPNOW_INVERT_MASK, (unsigned)mgr.espFsPolicy(), (unsigned)mgr.rawSwitches(), (unsigned)mgr.auxMapSel(), (unsigned long)g_dbgMaxUs);
  emitLine(buf, n);
  g_dbgMaxUs = 0;
}
#endif

void setup() {
  Serial.setTxBufferSize(1024);   // a status line is up to ~210 characters; emitLine() only writes when the whole line fits
  Serial.begin(115200);
  stm.begin();
  mgr.begin(millis());          // IDLE: BLE off, one HELLO so a running STM32 knows we (re)booted
  Serial.println("RC wireless coprocessor ready (BLE and ESP-NOW both off until the STM32 requests a session)");
}

void loop() {
  uint32_t now = millis();
  stm.poll([&](const btp::Frame &f) { mgr.rxStampUs = micros(); mgr.onFrame(f, millis()); });
  mgr.uartBadFrames = stm.parser().crcErrors + stm.parser().lengthErrors;   // reported to the STM32 display
  mgr.service(millis());
  statusLine(now);
#if ESPNOW_DEBUG_CHANNELS
  { const uint32_t t0 = micros(); espnowDebug(now); const uint32_t dt = micros() - t0; if (dt > g_dbgMaxUs) g_dbgMaxUs = dt; }
#endif
  yield();                      // schedules NimBLE without adding a fixed 1 ms loop sleep
}
