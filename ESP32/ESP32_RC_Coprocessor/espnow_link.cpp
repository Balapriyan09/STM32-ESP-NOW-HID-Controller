#include "espnow_link.h"
#include "app_config.h"
#include "espnow_config.h"
#include <WiFi.h>
#include <esp_now.h>
#include "espnow_config.h"
#if !ESPNOW_USE_NATIVE
#include <WifiEspNow.h>                 // yoursunny/WifiEspNow: only for the legacy transport (ESPNOW_USE_NATIVE 0)
#endif
#include <esp_now.h>
#include <esp_wifi.h>
#include <new>
#include "Transmitter.h"

// Transmitter::isConnected() differs between versions of espnow-rclink:
//   * some versions declare it but leave it undefined (your original tx.cpp supplied the body) -> set
//     ESPNOW_DEFINE_ISCONNECTED to 1 in app_config.h (weak definition, uses the private _state);
//   * newer versions do not have it at all (compile error "no member named isConnected") -> the default below:
//     the code detects at compile time whether the member exists and, if not, derives "receiver paired" from the
//     ESP-NOW peer list (the library adds the receiver as a peer when the pairing succeeds).
// "connected" only feeds the status flags shown on the STM32 and a counter; it never gates transmission.
#if ESPNOW_DEFINE_ISCONNECTED
__attribute__((weak)) bool EspNowRcLink::Transmitter::isConnected() const { return _state == TRANSMITTING; }
#endif

namespace {
alignas(EspNowRcLink::Transmitter) uint8_t s_mem[sizeof(EspNowRcLink::Transmitter)];
EspNowRcLink::Transmitter *s_tx = nullptr;

#if ESPNOW_MARK_PIN >= 0
inline void markHigh() { digitalWrite(ESPNOW_MARK_PIN, HIGH); }
inline void markLow()  { digitalWrite(ESPNOW_MARK_PIN, LOW); }
#else
inline void markHigh() {}
inline void markLow() {}
#endif

// True when at least one non-broadcast ESP-NOW peer is registered = a receiver has paired.
bool peerLinked() {
  esp_now_peer_info_t p;
  bool first = true;
  for (uint8_t guard = 0; guard < 20; ++guard) {
    if (esp_now_fetch_peer(first, &p) != ESP_OK) return false;
    first = false;
    bool broadcast = true;
    for (uint8_t i = 0; i < 6; ++i) if (p.peer_addr[i] != 0xFF) broadcast = false;
    if (!broadcast) return true;
  }
  return false;
}

// Overload resolution: the (int) overload is only viable when T has a usable isConnected(); otherwise the (long) one.
template <typename T> auto libConnected(const T &t, int) -> decltype(t.isConnected()) { return t.isConnected(); }
template <typename T> bool libConnected(const T &, long) { return peerLinked(); }

void applyLatencyLevers() {
#if ESPNOW_DISABLE_WIFI_PS
  esp_wifi_set_ps(WIFI_PS_NONE);
#endif
#if ESPNOW_PHY_RATE_MBPS > 0
  const wifi_phy_rate_t r = (ESPNOW_PHY_RATE_MBPS >= 24) ? WIFI_PHY_RATE_24M
                          : (ESPNOW_PHY_RATE_MBPS >= 12) ? WIFI_PHY_RATE_12M : WIFI_PHY_RATE_6M;
  esp_wifi_config_espnow_rate(WIFI_IF_AP, r);           // the library runs a (hidden) AP; set both, ignore the error of the unused one
  esp_wifi_config_espnow_rate(WIFI_IF_STA, r);
#endif
}
}  // namespace

// "Up" = ESP-NOW is initialised in the Wi-Fi stack. esp_now_get_peer_num() fails with ESP_ERR_ESPNOW_NOT_INIT otherwise.
bool EspNowLink::up() const {
  esp_now_peer_num_t n;
  return esp_now_get_peer_num(&n) == ESP_OK;
}

bool EspNowLink::start() {
  if (s_tx) return true;                       // already constructed (start() is idempotent)
#if ESPNOW_MARK_PIN >= 0
  pinMode(ESPNOW_MARK_PIN, OUTPUT); markLow();
#endif
  s_tx = new (s_mem) EspNowRcLink::Transmitter();
  begun_ = true;                               // from here stop() must clean up, even if begin() fails half way
  starts++;
  cost.reset(); age.reset(); gap.reset(); lastT0_ = 0;
  if (!s_tx->begin(true)) {                    // true = the library brings up Wi-Fi / its hidden AP itself, as tx.cpp does
    stop();                                    // softAP or WifiEspNow.begin() failed: report it NOW instead of after the start timeout
    return false;
  }
  return true;
}

StartState EspNowLink::startState() {
  if (!s_tx) return StartState::IDLE;
  if (!up() || WiFi.getMode() == WIFI_MODE_NULL) return StartState::PENDING;   // the manager bounds the wait
  applyLatencyLevers();                        // once, after ESP-NOW is really initialised
  return StartState::READY;
}

void EspNowLink::stop() {
  if (!begun_) return;
  if (s_tx) s_tx->end();                       // radio teardown FIRST: after this no receive/send callback can touch s_tx
  if (up()) {                                  // belt and braces if the library left it initialised: callbacks off, then deinit
    esp_now_unregister_recv_cb();
    esp_now_unregister_send_cb();
    esp_now_deinit();
  }
  if (s_tx) { s_tx->~Transmitter(); s_tx = nullptr; }
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);                         // Wi-Fi radio released
  begun_ = false;
  stops++;
}

bool EspNowLink::stopped() {
  return !s_tx && !up() && WiFi.getMode() == WIFI_MODE_NULL;
}

bool EspNowLink::connected()   { return s_tx && libConnected(*s_tx, 0); }
bool EspNowLink::advertising() { return s_tx && !libConnected(*s_tx, 0); }   // searching for / pairing with the receiver

void EspNowLink::pump() { if (s_tx) s_tx->update(); }

bool EspNowLink::diag(LinkDiag &d) const {
  if (!s_tx) return false;
  const EspNowRcLink::Transmitter::Stats &s = s_tx->stats();
  d.searching = (s_tx->state() == EspNowRcLink::Transmitter::DISCOVERING);
  d.channel = (uint8_t)s_tx->channel();
  for (uint8_t i = 0; i < 6; ++i) d.peer[i] = s_tx->peer()[i];
  d.pairReq = s.pairReqHeard; d.pairRes = s.pairResSent; d.rcSent = s.rcSent; d.sendFail = s.sendFail;
  d.rxValid = s.rxValid; d.fcAlive = s.fcAlive; d.fcData = s.fcData; d.ringFull = s.rxRingFull;
  d.rxRaw = s.rxRaw; d.badLen = s.rxBadLen; d.badSum = s.rxBadSum; d.addPeerFail = s.addPeerFail;
  d.lastType = s.lastRxType; d.lastLen = s.lastRxLen; d.lastErr = EspNowRcLink::Transmitter::lastEspError();
  return true;
}

bool EspNowLink::sendChannels(const uint16_t ch[8], uint32_t rxUs) {
  if (!s_tx) return false;
  markHigh();
  const uint32_t t0 = micros();
  for (uint8_t i = 0; i < 8; ++i) { s_tx->setChannel(i, ch[i]); lastCh[i] = ch[i]; }
  s_tx->commit();                              // library contract: nothing is sent unless a packet was committed
  s_tx->update();                              // transmit right now instead of waiting for the next loop pass
  const uint32_t t1 = micros();
  markLow();
  cost.add(t1 - t0);
  if (lastT0_ != 0) gap.add(t0 - lastT0_);
  lastT0_ = t0;
  if (rxUs != 0) age.add(t1 - rxUs);
  return true;
}
