// espnow_link.h - ESP-NOW RC-link output (Arduino target only). Wraps rtlopez/espnow-rclink's Transmitter, i.e. the
// SAME library, pairing procedure and on-air packet format as the original ESP32 transmitter sketch (tx.cpp), so the
// ESP-FC receiver needs no change. The ESP32 never reads sticks: channels arrive from the STM32 over UART.
//
// Lifecycle (driven only by ConnectionManager, only while an ESP-NOW session is requested):
//   start(): construct the Transmitter in static storage (no heap from this code) and call begin(true)
//   stop():  radio teardown (Transmitter::end) FIRST (callbacks can no longer run), then destroy the Transmitter, Wi-Fi OFF
//            -> the radio is free for BLE. Verified by stopped() before the manager reports IDLE.
#pragma once
#include <Arduino.h>
#include "connection_manager.h"

class EspNowLink : public EspNowOps {
 public:
  void configure(uint8_t hz, uint8_t auxMap, uint8_t fsPolicy) override { hz_ = hz; aux_ = auxMap; fs_ = fsPolicy; }
  bool start() override;
  StartState startState() override;
  void stop() override;
  bool stopped() override;
  bool connected() override;
  bool advertising() override;
  void ensureAdvertising() override {}
  void resetReport() override {}
  void pump() override;
  bool sendChannels(const uint16_t ch[8], uint32_t rxUs) override;

  // Measured ON THE DEVICE with micros() (these are real measurements of the ESP32 stages only):
  //   cost : set x8 + commit + update()        - CPU time of one hand-off
  //   age  : UART frame parsed -> hand-off done - ESP32 internal latency (excludes STM32, UART wire, air, receiver)
  //   gap  : time between two consecutive hand-offs - achieved TX rate / jitter / bursts
  struct Stat {
    uint32_t n = 0, minUs = 0xFFFFFFFFu, maxUs = 0; uint64_t sumUs = 0;
    void add(uint32_t v) { n++; sumUs += v; if (v < minUs) minUs = v; if (v > maxUs) maxUs = v; }
    uint32_t avg() const { return n ? (uint32_t)(sumUs / n) : 0; }
    uint32_t mn() const { return n ? minUs : 0; }
    void reset() { *this = Stat(); }
  };
  Stat cost, age, gap;

  // Diagnostics for the USB serial debug line (read-only snapshot of the Transmitter counters).
  struct LinkDiag {
    bool searching = true;            // true = still scanning channels for the receiver's PAIR_REQ
    uint8_t channel = 0;              // Wi-Fi channel currently used (scan position or the receiver's channel)
    uint8_t peer[6] = {0};            // receiver MAC once paired
    uint32_t pairReq = 0, pairRes = 0, rcSent = 0, sendFail = 0, rxValid = 0, fcAlive = 0, fcData = 0, ringFull = 0;
    uint32_t rxRaw = 0, badLen = 0, badSum = 0, addPeerFail = 0;   // rxRaw = every frame the radio delivered, any sender
    uint8_t lastType = 0, lastLen = 0;                              // most recent frame heard
    int lastErr = 0;                                                // last esp_now_* error code (0 = none)
  };
  bool diag(LinkDiag &d) const;       // false when no Transmitter exists (no ESP-NOW session)
  uint16_t lastCh[8] = {1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000};   // the last 8 values handed to the library
  uint32_t starts = 0, stops = 0;
 private:
  bool up() const;
  uint8_t hz_ = 100, aux_ = 0, fs_ = 0;
  uint32_t lastT0_ = 0;
  bool begun_ = false;
};
