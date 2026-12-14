#include "connection_manager.h"
#include "failsafe.h"
#include "rc_mapper.h"
#include "espnow_config.h"
#include <string.h>

using namespace btp;

static bool reached(uint32_t now, uint32_t t) { return (int32_t)(now - t) >= 0; }
static uint8_t sat8(uint32_t v) { return v > 255u ? 255u : (uint8_t)v; }

static bool sameJoystick(const Joystick &a, const Joystick &b) {
  for (uint8_t i = 0; i < 6; ++i) {
    if (a.axis[i] != b.axis[i]) return false;
  }
  return a.buttons == b.buttons && a.flags == b.flags;
}

// Sequence check for JOYSTICK_STATE / RC_CHANNELS / HEARTBEAT. Frames that are not newer are dropped (duplicates,
// reordering). But after an outage longer than 127 frames (~1 s of streaming) the sender's counter is
// more than half the range ahead and EVERY new frame would look old. So: RESYNC_RUN consecutive
// rejected frames whose sequence numbers increase by exactly 1 mean the sender simply moved on.
static constexpr uint8_t RESYNC_RUN = 4;

bool ConnectionManager::seqAccept(uint8_t seq) {
  if (!seqValid_ || seqIsNewer(lastSeq_, seq)) { rejectRun_ = 0; return true; }
  if (rejectRun_ != 0 && seq == (uint8_t)(lastRejected_ + 1)) rejectRun_++;
  else if (seq == lastSeq_) { /* exact duplicate: ignore, do not count */ }
  else rejectRun_ = 1;
  lastRejected_ = seq;
  if (rejectRun_ >= RESYNC_RUN) { rejectRun_ = 0; return true; }
  return false;
}

RadioOps &ConnectionManager::cur() const {
  if (kind_ == OutKind::ESPNOW && esp_) return *esp_;
  return ble_;                                      // also the harmless default while kind_ == NONE (BLE ops are inert until used)
}

void ConnectionManager::sendAck(uint8_t type, uint8_t ackedSeq, uint8_t result) {
  uint8_t p[2] = {ackedSeq, result};
  (void)link_.send(type, p, 2);
}

void ConnectionManager::sendEnterAck(OutKind k, uint8_t ackedSeq, uint8_t result) {
  sendAck(k == OutKind::ESPNOW ? ENTER_ESPNOW_MODE_ACK : ENTER_BLE_MODE_ACK, ackedSeq, result);
}

void ConnectionManager::sendHello(uint8_t type) {
  uint8_t p[HELLO_PAYLOAD];
  packHello(state_, failsafe::FW_VERSION, p);
  (void)link_.send(type, p, HELLO_PAYLOAD);
}

void ConnectionManager::begin(uint32_t now) {
  state_ = ESP_IDLE; kind_ = OutKind::NONE; pendingKind_ = OutKind::NONE;
  failsafe_ = latched_ = dirty_ = wasConnected_ = false; seqValid_ = false;
  exitAckPending_ = false; rcPending_ = false; safeTxStarted_ = false; lastQuiesceMs_ = now;
  joy_ = Joystick();
  lastRxMs_ = lastJoyMs_ = lastHbMs_ = lastSendMs_ = phaseMs_ = now; lastBadStateMs_ = now - failsafe::BAD_STATE_REPORT_MS;
  sendHello(HELLO);        // tells a running STM32 that the ESP32 (re)booted in IDLE; silent otherwise
}

void ConnectionManager::clearOutputs() {
  joy_ = Joystick(); failsafe_ = false; latched_ = false; dirty_ = false;
  rcPending_ = false; safeTxStarted_ = false;
}

uint32_t ConnectionManager::staleMs() const {
  return (kind_ == OutKind::ESPNOW) ? failsafe::espnowStaleMs(espHz_) : failsafe::UART_STALE_MS;
}

// Start the radio of kind k. Only ever called from IDLE (nothing else is running).
bool ConnectionManager::beginSession(OutKind k, uint32_t now) {
  kind_ = k;
  state_ = ESP_STARTING;
  phaseMs_ = now;
  if (k == OutKind::ESPNOW) {
    if (!esp_) return false;
    esp_->configure(espHz_, espAux_, espFs_);
    return esp_->start();
  }
  ble_.setOption(bleOpt_);
  return ble_.start();
}

// Begin the stop. IDLE ("output verified off") is only reported after cur().stopped() is true.
void ConnectionManager::goIdle(uint32_t now) {
  if (kind_ == OutKind::BLE && ble_.connected()) ble_.sendReport(mapper::neutral());   // host never keeps a pressed button / deflected axis
  if (kind_ == OutKind::ESPNOW && esp_ && state_ == ESP_ACTIVE && espFs_ == btp::ESPNOW_FS_SAFE) {
    uint16_t ch[rcmap::CHANNELS];                   // SAFE policy: the last frame on the air is the safe one (best effort)
    rcmap::safeFrame(ch);
    (void)esp_->sendChannels(ch, 0);
  }
  cur().stop();                                     // STOP policy: nothing to neutralise, the link just goes silent
  clearOutputs();
  wasConnected_ = false;
  state_ = ESP_STOPPING;
  phaseMs_ = now;
  finishStop(now);                                  // immediate when the stack stops synchronously
}

void ConnectionManager::finishStop(uint32_t now) {
  if (state_ != ESP_STOPPING || !cur().stopped()) return;
  cur().resetReport();
  state_ = ESP_IDLE;
  kind_ = OutKind::NONE;
  if (exitAckPending_) { exitAckPending_ = false; sendAck(EXIT_BLE_MODE_ACK, pendingExitSeq_, RES_OK); pendingKind_ = OutKind::NONE; }
  if (pendingKind_ != OutKind::NONE) {              // clean kind change: the old output is verified off, start the new one
    OutKind k = pendingKind_;
    pendingKind_ = OutKind::NONE;
    espHz_ = pendingHz_; espAux_ = pendingAux_; espFs_ = pendingFs_; bleOpt_ = pendingBleOpt_;
    if (!beginSession(k, now)) failStart(now, k == OutKind::ESPNOW ? RES_ESPNOW_INIT_FAILED : RES_BLE_INIT_FAILED);
  }
}

void ConnectionManager::failStart(uint32_t now, uint8_t result) {
  const OutKind k = kind_;
  startFailures++;
  lastStartResult_ = result;
  pendingKind_ = OutKind::NONE;
  goIdle(now);                                      // do not leave a half-started stack running
  sendEnterAck(k, pendingEnterSeq_, result);
}

HidReport ConnectionManager::effective() const {
  if (failsafe_ || latched_) return mapper::neutral();
  return mapper::map(joy_);
}

uint8_t ConnectionManager::espFlags(uint32_t now) const {
  uint8_t f = 0;
  if (state_ == ESP_ACTIVE) {
    RadioOps &r = cur();
    if (r.connected()) f |= ESPF_BLE_CONNECTED;          // generic meaning: peer connected / receiver linked
    if (r.advertising()) f |= ESPF_ADVERTISING;          // generic meaning: advertising / searching for the receiver
    if (!failsafe_ && (uint32_t)(now - lastJoyMs_) < staleMs()) f |= ESPF_UART_HEALTHY;
    if (failsafe_ || latched_) f |= ESPF_FAILSAFE;
  }
  return f;
}

void ConnectionManager::handleEnter(OutKind k, const Frame &f, uint32_t now) {
  lastSeq_ = f.seq; seqValid_ = true;                   // new session: re-seed sequence tracking
  uint8_t hz = espHz_, aux = espAux_, fs = espFs_, bopt = bleOpt_;
  if (k == OutKind::ESPNOW) {
    if (!esp_) { sendEnterAck(k, f.seq, RES_UNSUPPORTED); return; }
    if (f.len < ENTER_ESPNOW_PAYLOAD || f.payload[0] < ESPNOW_HZ_MIN || f.payload[0] > ESPNOW_HZ_MAX ||
        f.payload[1] >= rcmap::AUX_MAP_COUNT || f.payload[2] >= ESPNOW_FS_COUNT) {
      sendEnterAck(k, f.seq, RES_BAD_PAYLOAD);
      return;
    }
    hz = f.payload[0]; aux = f.payload[1]; fs = f.payload[2];
#if ESPNOW_FAILSAFE_POLICY >= 0
    fs = (uint8_t)ESPNOW_FAILSAFE_POLICY;                 // espnow_config.h pins the policy on the ESP32 side
#endif
  } else {
    bopt = (f.len >= 3 && f.payload[2] < BLE_OPT_COUNT) ? f.payload[2] : (uint8_t)BLE_OPT_FAST;   // old 1-byte form = default
  }

  if (state_ == ESP_ACTIVE && kind_ == k) {
    if (k == OutKind::BLE || (hz == espHz_ && aux == espAux_ && fs == espFs_)) { sendEnterAck(k, f.seq, RES_OK); return; }   // idempotent
  }
  if (state_ == ESP_ACTIVE) {                           // other kind (or changed ESP-NOW options): verified stop, then start
    modeSwitches++;
    pendingKind_ = k; pendingHz_ = hz; pendingAux_ = aux; pendingFs_ = fs; pendingBleOpt_ = bopt; pendingEnterSeq_ = f.seq;
    goIdle(now);                                        // may complete synchronously and start the new kind
    return;
  }
  if (state_ == ESP_STARTING) {
    if (kind_ == k) pendingEnterSeq_ = f.seq;           // ACK follows the verification
    return;                                             // different kind: the STM32 retries ENTER after the ACK/ERROR
  }
  if (state_ == ESP_STOPPING) return;                   // finish the stop first; the STM32 retries ENTER

  // IDLE
  pendingEnterSeq_ = f.seq;
  espHz_ = hz; espAux_ = aux; espFs_ = fs; bleOpt_ = bopt;
  if (!beginSession(k, now)) failStart(now, k == OutKind::ESPNOW ? RES_ESPNOW_INIT_FAILED : RES_BLE_INIT_FAILED);
}

void ConnectionManager::onFrame(const Frame &f, uint32_t now) {
  lastRxMs_ = now;
  switch (f.type) {
    case HELLO:
      lastSeq_ = f.seq; seqValid_ = true;                 // STM32 side (re)started its counter
      sendHello(HELLO_ACK);                               // answered in EVERY state: the STM32 learns whether a session is on
      break;

    case HELLO_ACK:
      break;

    case ENTER_BLE_MODE:
      handleEnter(OutKind::BLE, f, now);
      break;

    case ENTER_ESPNOW_MODE:
      handleEnter(OutKind::ESPNOW, f, now);
      break;

    case EXIT_BLE_MODE:                                   // generic: stops whichever session is active
      if (!seqValid_ || seqIsNewer(lastSeq_, f.seq)) lastSeq_ = f.seq;
      seqValid_ = true;
      pendingExitSeq_ = f.seq;
      pendingKind_ = OutKind::NONE;                       // an explicit exit cancels a queued kind change
      if (state_ == ESP_IDLE) { sendAck(EXIT_BLE_MODE_ACK, f.seq, RES_OK); break; }      // already verified off
      exitAckPending_ = true;
      if (state_ == ESP_STOPPING) {
        finishStop(now);                                  // timeout / STOP_FAILED reply is handled in service()
      } else {
        goIdle(now);                                      // STARTING / ACTIVE
      }
      break;

    case RELEASE_ALL_BUTTONS:
      if (state_ == ESP_ACTIVE) {
        latched_ = true; dirty_ = true; joy_ = Joystick();
        rcPending_ = false;                               // ESP-NOW: nothing queued is sent; policy action until the next valid frame
      }
      break;

    case JOYSTICK_STATE: {
      if (state_ != ESP_ACTIVE || kind_ != OutKind::BLE) {
        badState++;
        if (reached(now, lastBadStateMs_ + failsafe::BAD_STATE_REPORT_MS)) {
          lastBadStateMs_ = now;
          uint8_t p[2] = {RES_BAD_STATE, 0};
          (void)link_.send(ERROR_MSG, p, 2);              // lets the STM32 notice we are not in BLE mode
        }
        break;
      }
      if (!seqAccept(f.seq)) { joystickDropped++; break; }                           // duplicate / out of order
      Joystick j;
      if (!unpackJoystick(f.payload, f.len, j)) { joystickDropped++; break; }
      lastSeq_ = f.seq; seqValid_ = true;
      // Keep the UART freshness timer running on every valid frame, but only queue a
      // BLE report when its actual HID-visible state changes or a failsafe/latch clears.
      // This avoids pushing identical 200 Hz idle reports into a slower BLE connection.
      const bool outputChanged = !sameJoystick(joy_, j) || failsafe_ || latched_;
      joy_ = j;
      lastJoyMs_ = now;
      failsafe_ = false; latched_ = false;
      if (outputChanged) dirty_ = true;
      joystickAccepted++;
      break;
    }

    case RC_CHANNELS:
      onRcChannels(f, now);
      break;

    case HEARTBEAT:
      if (!seqAccept(f.seq)) break;
      lastSeq_ = f.seq; seqValid_ = true;
      break;

    default:
      break;
  }
}

// ESP-NOW: validate and STORE only. The radio is driven from service() (same loop pass), once, with the newest state.
void ConnectionManager::onRcChannels(const Frame &f, uint32_t now) {
  if (state_ != ESP_ACTIVE || kind_ != OutKind::ESPNOW) {
    badState++;
    if (reached(now, lastBadStateMs_ + failsafe::BAD_STATE_REPORT_MS)) {
      lastBadStateMs_ = now;
      uint8_t p[2] = {RES_BAD_STATE, 0};
      (void)link_.send(ERROR_MSG, p, 2);                // STM32 re-enters its session
    }
    return;
  }
  if (!seqAccept(f.seq)) { joystickDropped++; return; }
  RcState r;
  if (!unpackRcState(f.payload, f.len, r)) { joystickDropped++; return; }
  lastSeq_ = f.seq; seqValid_ = true;
  lastJoyMs_ = now;
  joystickAccepted++;
  if (r.flags & JOYF_INPUT_INVALID) {                   // STM32 inputs untrustworthy: policy action (silence / safe frame)
    if (!failsafe_) failsafeEntries++;
    failsafe_ = true; latched_ = false; rcPending_ = false;
    return;
  }
  if (r.flags & JOYF_SAFE_FRAME) espSafeValuesRx++;     // the STM32's configured safe values: transmitted like any frame
  if (rcPending_) espCoalesced++;                       // an older stored frame is replaced, never sent late
  rc_ = r; rcRxUs_ = rxStampUs; rcPending_ = true;
  failsafe_ = false; latched_ = false; safeTxStarted_ = false;
}

void ConnectionManager::sendHeartbeat(uint32_t now) {
  uint8_t p[HB_EXT_PAYLOAD];
  p[0] = state_;
  p[1] = espFlags(now);
  p[2] = (uint8_t)(reportsSent & 0xFF);
  p[3] = (uint8_t)((reportsSent >> 8) & 0xFF);
  p[4] = sat8(bleDisconnects);
  p[5] = sat8(failsafeEntries);
  p[6] = sat8(joystickDropped);
  p[7] = sat8(uartBadFrames);
  if (link_.send(HEARTBEAT, p, HB_EXT_PAYLOAD)) lastHbMs_ = now;
}

// BLE session: connection tracking, UART failsafe (neutral report), change-driven HID report.
void ConnectionManager::serviceBle(uint32_t now) {
  // 2. BLE connection tracking
  bool conn = ble_.connected();
  if (wasConnected_ && !conn) {                           // host went away: forget everything transient
    bleDisconnects++;
    joy_ = Joystick(); latched_ = false; dirty_ = false;
    ble_.resetReport();
  }
  if (!wasConnected_ && conn) dirty_ = true;              // fresh connection: send the current state once
  wasConnected_ = conn;
  if (!conn) ble_.ensureAdvertising();

  // 3. UART failsafe: stale joystick data is never replayed
  if (!failsafe_ && reached(now, lastJoyMs_ + failsafe::UART_STALE_MS)) {
    failsafe_ = true; failsafeEntries++; dirty_ = true;
  }

  // 4. HID report: on new data / state change, paced to the link's connection interval, plus a slow refresh so that a
  //    notification dropped by the stack (no error is reported by the library) is always healed within HID_REFRESH_MS.
  const uint32_t gap = (bleOpt_ == BLE_OPT_SAFE) ? failsafe::HID_MIN_INTERVAL_SAFE_MS : failsafe::HID_MIN_INTERVAL_MS;
  if (conn && !dirty_ && reached(now, lastSendMs_ + failsafe::HID_REFRESH_MS)) dirty_ = true;
  if (conn && dirty_ && reached(now, lastSendMs_ + gap)) {
    ble_.sendReport(effective());
    reportsSent++;
    lastSendMs_ = now;
    dirty_ = false;
  }
}

// ESP-NOW session: library housekeeping, failsafe, and the ONE transmit per pass of the newest stored state.
//   Failsafe action = the STM32 policy carried in ENTER_ESPNOW_MODE:
//     STOP -> SILENCE: nothing is committed, so the receiver's own failsafe runs (needs the library to transmit only
//             committed packets - bench test T6), SAFE -> a safe frame at the stream rate.
//   Stale data is never replayed in either case.
void ConnectionManager::serviceEspNow(uint32_t now) {
  esp_->pump();
  bool conn = esp_->connected();
  if (wasConnected_ && !conn) bleDisconnects++;           // counter reused: receiver link losses
  wasConnected_ = conn;
  if (reached(now, lastQuiesceMs_ + failsafe::QUIESCE_PERIOD_MS)) { lastQuiesceMs_ = now; ble_.quiesce(); }   // BLE stays dark

  if (!failsafe_ && reached(now, lastJoyMs_ + staleMs())) {
    failsafe_ = true; failsafeEntries++; rcPending_ = false;
  }
  if (failsafe_ || latched_) {
    if (espFs_ == ESPNOW_FS_SAFE &&
        (!safeTxStarted_ || reached(now, lastSafeTxMs_ + failsafe::espnowPeriodMs(espHz_)))) {
      uint16_t ch[rcmap::CHANNELS];
      rcmap::safeFrame(ch);
      if (esp_->sendChannels(ch, 0)) espSafeTx++;
      safeTxStarted_ = true; lastSafeTxMs_ = now;
    }
    return;
  }
  if (rcPending_) {
    uint16_t ch[rcmap::CHANNELS];
    rcmap::map(rc_, espAux_, ch);
    rcPending_ = false;
    if (esp_->sendChannels(ch, rcRxUs_)) reportsSent++;
  }
}

void ConnectionManager::service(uint32_t now) {
  if (state_ == ESP_IDLE) {                               // IDLE (= RC mode): both radios off. BLE advertising must never survive a stop,
    if (reached(now, lastQuiesceMs_ + failsafe::QUIESCE_PERIOD_MS)) { lastQuiesceMs_ = now; ble_.quiesce(); }   // (no-op if BLE was never started)
    return;
  }

  // 1. long UART silence: the session is not left running on its own (also while still starting)
  if ((state_ == ESP_ACTIVE || state_ == ESP_STARTING) && reached(now, lastRxMs_ + failsafe::UART_SHUTDOWN_MS)) {
    shutdowns++; pendingKind_ = OutKind::NONE; goIdle(now); return;
  }

  if (state_ == ESP_STOPPING) {                           // verified stop, bounded
    finishStop(now);
    if (state_ == ESP_STOPPING && reached(now, phaseMs_ + failsafe::BLE_STOP_TIMEOUT_MS)) {
      stopFailures++;
      if (exitAckPending_) { exitAckPending_ = false; sendAck(EXIT_BLE_MODE_ACK, pendingExitSeq_, RES_STOP_FAILED); }
      cur().stop(); phaseMs_ = now;                       // keep trying; never claim IDLE unverified
    }
    return;
  }

  if (state_ == ESP_STARTING) {                           // verified start, bounded
    const uint32_t limit = (kind_ == OutKind::ESPNOW) ? failsafe::ESPNOW_START_TIMEOUT_MS : failsafe::BLE_START_TIMEOUT_MS;
    const uint8_t initFail = (kind_ == OutKind::ESPNOW) ? RES_ESPNOW_INIT_FAILED : RES_BLE_INIT_FAILED;
    switch (cur().startState()) {
      case BleStart::READY:
        state_ = ESP_ACTIVE;
        clearOutputs();
        lastJoyMs_ = lastHbMs_ = now;
        wasConnected_ = false;
        lastStartResult_ = RES_OK;
        sendEnterAck(kind_, pendingEnterSeq_, RES_OK);
        break;
      case BleStart::FAILED_INIT: failStart(now, initFail); break;
      case BleStart::FAILED_ADV:  failStart(now, kind_ == OutKind::ESPNOW ? initFail : (uint8_t)RES_ADV_FAILED); break;
      case BleStart::IDLE:        failStart(now, initFail); break;
      case BleStart::PENDING:
      default:
        if (reached(now, phaseMs_ + limit)) { startTimeouts++; failStart(now, initFail); }
        break;
    }
    return;
  }

  // ---- ESP_ACTIVE ----
  if (kind_ == OutKind::ESPNOW) serviceEspNow(now); else serviceBle(now);

  // 5. heartbeat to the STM32
  if (reached(now, lastHbMs_ + failsafe::HEARTBEAT_MS)) sendHeartbeat(now);
}
