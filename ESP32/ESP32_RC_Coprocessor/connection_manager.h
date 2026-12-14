// connection_manager.h - ESP32 MODE MANAGER: frames in, outputs (BLE HID report or ESP-NOW RC packet) and replies out.
//
// One session at a time. The session kind is chosen by the STM32 (ENTER_BLE_MODE / ENTER_ESPNOW_MODE) and decides
// which RadioOps is started; the other one is never initialised, polled or called. A kind change always passes
// through a VERIFIED stop of the running kind. RC mode (nRF24 on the STM32) is not an ESP32 session: the ESP32 is IDLE.
//
// ESP-NOW data path (lowest latency, no stale data):
//   onFrame(RC_CHANNELS) only validates + stores the newest state            (no radio call in the parse path)
//   service()            sends the NEWEST stored state once per loop pass    (same pass => no added delay; a UART burst
//                        after a stall yields ONE packet, never a burst of stale ones)
//
// No Arduino dependency: BLE, ESP-NOW and UART are reached through small interfaces, so the whole
// machine is exercised by the host tests (test/).
#pragma once
#include <stdint.h>
#include "protocol_parser.h"
#include "joystick_mapper.h"
#include "radio_ops.h"

struct BleOps : RadioOps {              // implemented by ble_gamepad.cpp
  virtual void sendReport(const HidReport &r) = 0;
  virtual void setOption(uint8_t opt) { (void)opt; }   // STM32 menu option (btp::BLE_OPT_*), delivered before start()
  virtual void quiesce() {}                            // keep an INACTIVE BLE stack silent (no stray advertising)
};

struct EspNowOps : RadioOps {           // implemented by espnow_link.cpp
  // Called once per session before start(): stream rate, AUX map and failsafe policy (validated by the manager).
  virtual void configure(uint8_t hz, uint8_t auxMap, uint8_t fsPolicy) = 0;
  virtual void pump() = 0;              // non-blocking: library housekeeping (pairing, TX of a committed packet)
  // set + commit + transmit NOW (event driven, no extra timer). rxUs = micros() when the UART frame was parsed
  // (0 = unknown / not a data frame). Returns true when a packet was handed to the library.
  virtual bool sendChannels(const uint16_t ch[8], uint32_t rxUs) = 0;
};

struct LinkOps {                        // implemented by uart_receiver.cpp
  virtual ~LinkOps() {}
  virtual bool send(uint8_t type, const uint8_t *payload, uint8_t len) = 0;   // false = TX full, drop
};

enum class OutKind : uint8_t { NONE = 0, BLE = 1, ESPNOW = 2 };

class ConnectionManager {
 public:
  // esp may be nullptr (BLE-only build / legacy tests): ENTER_ESPNOW_MODE is then refused with RES_UNSUPPORTED.
  ConnectionManager(BleOps &ble, LinkOps &link, EspNowOps *esp = nullptr) : ble_(ble), esp_(esp), link_(link) {}
  void begin(uint32_t now);                         // boot: IDLE, announce with one HELLO
  void onFrame(const btp::Frame &f, uint32_t now);
  void service(uint32_t now);                       // call every loop pass, right after the UART poll

  uint8_t  state() const { return state_; }
  OutKind  kind() const { return kind_; }
  uint8_t  lastStartResult() const { return lastStartResult_; }
  bool     failsafeActive() const { return failsafe_; }
  uint8_t  espFlags(uint32_t now) const;
  uint8_t  espHz() const { return espHz_; }
  uint8_t  rawSwitches() const { return rc_.switches; }   // diagnostics: last RC_CHANNELS switches byte
  uint8_t  auxMapSel() const { return espAux_; }
  uint8_t  espFsPolicy() const { return espFs_; }
  // statistics (for ESP-NOW: reportsSent = RC packets handed to the link, bleDisconnects = link losses)
  uint32_t joystickAccepted = 0, joystickDropped = 0, reportsSent = 0, failsafeEntries = 0,
           shutdowns = 0, bleDisconnects = 0, badState = 0,
           startFailures = 0, stopFailures = 0, startTimeouts = 0, modeSwitches = 0;
  uint32_t uartBadFrames = 0;                       // set by the sketch from the parser (CRC + length errors)
  uint32_t rxStampUs = 0;                           // the sketch sets micros() just before onFrame(): feeds latency stats
  uint32_t espCoalesced = 0;                        // ESP-NOW: stored frames replaced by a newer one before being sent
  uint32_t espSafeTx = 0;                           // ESP-NOW: safe frames transmitted (failsafe policy SAFE)
  uint32_t espSafeValuesRx = 0;                     // ESP-NOW: frames the STM32 flagged as its configured safe values

 private:
  RadioOps &cur() const;                            // the ONE active output (kind_); BLE when kind_ == NONE
  bool seqAccept(uint8_t seq);                      // newer-than check + resync after a long outage
  void sendAck(uint8_t type, uint8_t ackedSeq, uint8_t result);
  void sendEnterAck(OutKind k, uint8_t ackedSeq, uint8_t result);
  void sendHello(uint8_t type);
  void handleEnter(OutKind k, const btp::Frame &f, uint32_t now);
  bool beginSession(OutKind k, uint32_t now);       // start the radio of kind k (state_ -> STARTING)
  void goIdle(uint32_t now);                        // begin the verified stop (-> STOPPING -> IDLE)
  void finishStop(uint32_t now);
  void failStart(uint32_t now, uint8_t result);
  void sendHeartbeat(uint32_t now);
  void clearOutputs();
  void serviceBle(uint32_t now);
  void serviceEspNow(uint32_t now);
  void onRcChannels(const btp::Frame &f, uint32_t now);
  uint32_t staleMs() const;
  HidReport effective() const;

  BleOps &ble_; EspNowOps *esp_; LinkOps &link_;
  uint8_t  state_ = btp::ESP_IDLE;
  OutKind  kind_ = OutKind::NONE;                   // kind of the running / starting / stopping session
  OutKind  pendingKind_ = OutKind::NONE;            // kind to start right after the current stop finished
  uint8_t  pendingHz_ = 100, pendingAux_ = 0, pendingFs_ = 0, pendingBleOpt_ = 0;
  uint8_t  lastSeq_ = 0;  bool seqValid_ = false;
  uint32_t lastRxMs_ = 0;           // any valid frame from the STM32
  uint32_t lastJoyMs_ = 0;          // last valid JOYSTICK_STATE / RC_CHANNELS
  uint32_t lastHbMs_ = 0, lastSendMs_ = 0, lastBadStateMs_ = 0, lastQuiesceMs_ = 0, lastSafeTxMs_ = 0;
  uint8_t  rejectRun_ = 0, lastRejected_ = 0;
  btp::Joystick joy_;
  btp::RcState  rc_;                                // ESP-NOW: newest accepted state, waiting for the next service()
  uint32_t rcRxUs_ = 0;
  bool     rcPending_ = false, safeTxStarted_ = false;
  uint8_t  espHz_ = 100, espAux_ = 0, espFs_ = 0, bleOpt_ = 0;
  uint8_t  pendingEnterSeq_ = 0, pendingExitSeq_ = 0, lastStartResult_ = 0;
  bool     exitAckPending_ = false;
  uint32_t phaseMs_ = 0;                            // start of STARTING / STOPPING
  bool failsafe_ = false, latched_ = false, dirty_ = false, wasConnected_ = false;
};
