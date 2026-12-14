// verify_vs_txcpp.cpp - host verification of the coprocessor's ESP-NOW output against the original tx.cpp.
// Uses the REAL Transmitter.cpp (the library class that talks to the receiver), the REAL rc_mapper (STM32 state ->
// channels) and tx.cpp's own shaping code (txcpp_math.h, extracted verbatim). Frames are decoded by an INDEPENDENT
// decoder written from the documented wire format (byte offsets, not the Protocol.h structs).
//   1. wire format          : independent decode, checksum, size
//   2. pairing / link flow  : PAIR_REQ -> PAIR_RES, channel scan, peer filtering, silence when nothing is committed
//   3. tx.cpp equivalence   : same physical stick positions -> same 14-byte frames (exact at the points that matter,
//                             bounded difference elsewhere = deadzone shaping), all 16 AUX combinations
//   4. tx.cpp latency source: EMA step response (the lag the coprocessor path does not have)
#include "Arduino.h"
#include "WifiEspNow.h"     // both radio stand-ins are always available; the active one is chosen by ESPNOW_USE_NATIVE
#include "esp_now.h"
#include "Transmitter.h"
#include "rc_mapper.h"
#include "espnow_config.h"
#include "txcpp_math.h"
#include <cstdio>
#include <vector>

uint32_t g_millis = 0;
int g_lastWifiChannel = 0;
std::vector<HostFrame> g_sent;
WifiEspNowRxCb g_rxCb = nullptr;
void *g_rxArg = nullptr;
esp_now_recv_cb_t g_nativeCb = nullptr;
bool g_nativeInit = false;
std::vector<esp_now_peer_info_t> g_peers;
bool g_failAddPeer = false;

static int fails = 0, checks = 0;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

using EspNowRcLink::Transmitter;
static const uint8_t RX_MAC[6] = {0x24, 0x6F, 0x28, 0x00, 0x00, 0x01};   // the drone
static const uint8_t OTHER_MAC[6] = {0x24, 0x6F, 0x28, 0x00, 0x00, 0x99};

// ---------------- independent wire-format helpers (offsets from the documented frame, not from Protocol.h) -------------
static uint8_t xsum(const uint8_t *d, size_t n) { uint8_t c = 0x55; for (size_t i = 0; i < n; i++) c ^= d[i]; return c; }
// Deliver a frame exactly where the active transport's receive callback would run.
static void deliver(const uint8_t *mac, const uint8_t *d, size_t n) {
#if ESPNOW_USE_NATIVE
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_now_recv_info_t info = {const_cast<uint8_t *>(mac), nullptr, nullptr};
  g_nativeCb(&info, d, (int)n);
#else
  g_nativeCb(mac, d, (int)n);
#endif
#else
  g_rxCb(mac, d, n, g_rxArg);
#endif
}
static void inject(const uint8_t *mac, std::vector<uint8_t> payload) {
  payload.push_back(xsum(payload.data(), payload.size()));
  deliver(mac, payload.data(), payload.size());
}
static void injectRaw(const uint8_t *mac, std::vector<uint8_t> frame) { deliver(mac, frame.data(), frame.size()); }
// RC_DATA: [0]=type 0x01, [1..8]=ch1..ch4 int16 LE (us), [9..12]=ch5..ch8 int8 ((us-1500)/5), [13]=xor checksum (init 0x55)
static bool decodeRc(const std::vector<uint8_t> &f, uint16_t out[8]) {
  if (f.size() != 14 || f[0] != 0x01 || xsum(f.data(), 13) != f[13]) return false;
  for (int i = 0; i < 4; i++) out[i] = (uint16_t)(f[1 + 2 * i] | (f[2 + 2 * i] << 8));
  for (int i = 0; i < 4; i++) out[4 + i] = (uint16_t)(1500 + (int8_t)f[9 + i] * 5);
  return true;
}
static void pairUp(Transmitter &t, uint8_t ch = 7) {
  inject(RX_MAC, {0xFE, ch});          // PAIR_REQ{channel}
  t.update();
}
static std::vector<uint8_t> lastFrameTo(const uint8_t *mac) {
  for (size_t i = g_sent.size(); i-- > 0;) if (!memcmp(g_sent[i].mac, mac, 6)) return g_sent[i].data;
  return {};
}

// ---------------- 1 + 2: wire format and link flow ----------------
static void t_wire_and_pairing() {
  static_assert(sizeof(EspNowRcLink::MessageRc) == 14, "RC_DATA must be 14 bytes");
  static_assert(sizeof(EspNowRcLink::MessagePairResponse) == 2 && sizeof(EspNowRcLink::MessagePairRequest) == 3, "pair frames");
  g_sent.clear(); g_millis = 0;
  Transmitter t; CHECK(t.begin(true) == 1, "begin");
  CHECK(t.state() == Transmitter::DISCOVERING && t.channel() == 7, "starts discovering on channel 7 (%u)", (unsigned)t.channel());

  // channel scan: first hop at once to 8, then every 200 ms through 13 and back to 1
  std::vector<std::pair<uint32_t, int>> hops; size_t last = t.channel();
  for (g_millis = 0; g_millis <= 3000; g_millis++) { t.update(); if (t.channel() != last) { last = t.channel(); hops.push_back({g_millis, (int)last}); } }
  CHECK(hops.size() >= 14, "hops %zu", hops.size());
  const int expectCh[] = {8, 9, 10, 11, 12, 13, 1, 2, 3};
  for (size_t i = 0; i < 9 && i < hops.size(); i++) {
    CHECK(hops[i].second == expectCh[i], "hop %zu -> ch %d (want %d)", i, hops[i].second, expectCh[i]);
    CHECK(hops[i].first == 200u * i, "hop %zu at %u ms (want %zu)", i, hops[i].first, (size_t)(200 * i));
  }
  CHECK(g_sent.empty(), "nothing is transmitted while searching");

  // pairing: PAIR_REQ{ch 9} from the drone -> follow its channel, remember its MAC, answer PAIR_RES (0xFF + csum)
  g_millis = 5000; pairUp(t, 9);
  CHECK(t.state() == Transmitter::TRANSMITTING && t.channel() == 9 && g_lastWifiChannel == 9, "paired on the receiver's channel");
  CHECK(!memcmp(t.peer(), RX_MAC, 6), "peer MAC remembered");
  std::vector<uint8_t> res = lastFrameTo(RX_MAC);
  CHECK(res.size() == 2 && res[0] == 0xFF && res[1] == (uint8_t)(0x55 ^ 0xFF), "PAIR_RES = FF AA (got %zu bytes)", res.size());
  CHECK(t.stats().pairReqHeard == 1 && t.stats().pairResSent == 1, "counters after pairing");

  // RC_DATA only when committed, once per commit (silence otherwise: the STOP failsafe relies on this)
  size_t n0 = g_sent.size();
  t.update(); CHECK(g_sent.size() == n0, "no RC_DATA without commit");
  for (int i = 0; i < 8; i++) t.setChannel(i, 1500);
  t.setChannel(2, 1000); t.setChannel(4, 2000);
  t.commit(); t.update();
  CHECK(g_sent.size() == n0 + 1, "one RC_DATA per commit");
  if (g_sent.size() != n0 + 1) return;           // nothing reached the radio: the rest of this test is meaningless
  uint16_t ch[8]; CHECK(decodeRc(g_sent.back().data, ch), "RC_DATA decodes with a valid checksum");
  CHECK(ch[0] == 1500 && ch[2] == 1000 && ch[4] == 2000 && ch[5] == 1500, "RC_DATA values %u %u %u %u", ch[0], ch[2], ch[4], ch[5]);
  CHECK(!memcmp(g_sent.back().mac, RX_MAC, 6), "RC_DATA addressed to the drone");
  t.update(); CHECK(g_sent.size() == n0 + 1, "no repeat without a new commit");

  // peer filtering: other devices cannot hijack the link; the paired drone can re-pair (it was restarted)
  n0 = g_sent.size(); inject(OTHER_MAC, {0xFE, 5}); t.update();
  CHECK(g_sent.size() == n0 && !memcmp(t.peer(), RX_MAC, 6) && t.channel() == 9, "foreign PAIR_REQ ignored while linked");
  inject(RX_MAC, {0xFE, 9}); t.update();
  CHECK(g_sent.size() == n0 + 1 && t.stats().pairReqHeard == 2, "same drone may re-pair");

  // invalid input is dropped
  Transmitter u; u.begin(true);
  inject(RX_MAC, {0xFE, 0}); inject(RX_MAC, {0xFE, 14}); u.update();
  CHECK(u.state() == Transmitter::DISCOVERING, "PAIR_REQ with channel 0 / 14 ignored");
  injectRaw(RX_MAC, {0xFE, 7, 0x00}); u.update();
  CHECK(u.state() == Transmitter::DISCOVERING, "bad checksum ignored");
  inject(RX_MAC, {0xFE, 7}); u.update();
  CHECK(u.state() == Transmitter::TRANSMITTING, "valid PAIR_REQ accepted");

  // keep-alives only count from the paired drone
  inject(RX_MAC, {0x10}); inject(OTHER_MAC, {0x10}); u.update();   // 0x10 = FC_ALIVE
  CHECK(u.stats().fcAlive == 1, "FC_ALIVE counted only from the paired peer (%u)", (unsigned)u.stats().fcAlive);

  // (own scope at the end: a second Transmitter takes over the single receive hook, the firmware only ever has one)
  // receive diagnostics: every delivered frame is counted, invalid ones by reason, the last type/length is remembered
  {
    Transmitter w; w.begin(true);
    inject(RX_MAC, {0xFE, 7});                 // valid PAIR_REQ
    injectRaw(RX_MAC, {0xFE, 7, 0x00});        // bad checksum
    injectRaw(RX_MAC, {0xFE});                 // too short
    injectRaw(RX_MAC, std::vector<uint8_t>(40, 0x01));   // too long
    w.update();
    const Transmitter::Stats &st = w.stats();
    CHECK(st.rxRaw == 4 && st.rxValid == 1 && st.rxBadSum == 1 && st.rxBadLen == 2, "rx counters raw=%u valid=%u badSum=%u badLen=%u",
          (unsigned)st.rxRaw, (unsigned)st.rxValid, (unsigned)st.rxBadSum, (unsigned)st.rxBadLen);
    CHECK(st.lastRxType == 0x01 && st.lastRxLen == 40, "last frame heard type=%02X len=%u", (unsigned)st.lastRxType, (unsigned)st.lastRxLen);
  }
#if ESPNOW_USE_NATIVE
  // native transport: the drone is registered as a peer on the soft-AP interface BEFORE PAIR_RES is sent
  CHECK(esp_now_is_peer_exist(RX_MAC) && !g_peers.empty() && g_peers.back().ifidx == WIFI_IF_AP && g_peers.back().channel == 0, "peer registered on the AP interface");
  {
    g_peers.clear(); g_failAddPeer = true; g_sent.clear();
    Transmitter f; f.begin(true); inject(RX_MAC, {0xFE, 7}); f.update();
    CHECK(f.stats().addPeerFail == 1 && f.stats().sendFail == 1 && g_sent.empty() && Transmitter::lastEspError() != 0,
          "add_peer failure is visible: addPeerFail=%u sendFail=%u err=%d", (unsigned)f.stats().addPeerFail, (unsigned)f.stats().sendFail, Transmitter::lastEspError());
    g_failAddPeer = false;
  }
#endif

}

// ---------------- 3: tx.cpp equivalence ----------------
// A physical stick position p in [-1,+1], positive = up / right. tx.cpp inverts all four axes for its own wiring, i.e. its
// ADC FALLS as the stick goes up/right; the STM32 default (reversed = 0) needs the ADC to RISE. Both are modelled so
// that the OUTPUT is the standard polarity (stick up/right -> channel high); the polarity itself is wiring, see README.
static int txcppAdc(double p, bool throttle) {
  if (throttle) return (int)lround(4095.0 * (1.0 - (p + 1.0) / 2.0));
  return p > 0 ? (int)lround(2048.0 - p * 2048.0) : (int)lround(2048.0 + (-p) * (4095.0 - 2048.0));
}
static int stm32Adc(double p, bool throttle) {
  if (throttle) return (int)lround((p + 1.0) / 2.0 * 4095.0);
  return p > 0 ? (int)lround(2048.0 + p * (4095.0 - 2048.0)) : (int)lround(2048.0 + p * 2048.0);
}
// verbatim logic of InputProcessor_NormalizeStick (STM32 Core/Src/input_processor.c), default calibration min 0 / center 2048 / max 4095, deadzone 80
static int16_t stm32Normalize(uint16_t raw) {
  const int32_t center = 2048, mn = 0, mx = 4095, dz = 80;
  int32_t c = (int32_t)raw - center;
  if (c >= -dz && c <= dz) return 0;
  int32_t span = c < 0 ? center - mn : mx - center; if (span < 1) span = 1;
  int32_t v = (c * 1000) / span; return (int16_t)(v < -1000 ? -1000 : v > 1000 ? 1000 : v);
}
struct Pos { double pitch, roll, thr, yaw; unsigned aux; };   // aux bit i = AUX(i+1) on

static void txcppChannels(const Pos &s, uint16_t out[8]) {
  EmaFilter fp, fr, ft, fy; float p = 0, r = 0, t = 0, y = 0;
  for (int i = 0; i < 400; i++) {                                   // converge the EMA (steady state)
    p = fp.update((float)txcppAdc(s.pitch, false)); r = fr.update((float)txcppAdc(s.roll, false));
    t = ft.update((float)txcppAdc(s.thr, true));    y = fy.update((float)txcppAdc(s.yaw, false));
  }
  const float c = 2048.0f;
  out[0] = (uint16_t)mapCenteredAxis(p, c, true, 0);
  out[1] = (uint16_t)mapCenteredAxis(r, c, true, 0);
  out[2] = (uint16_t)mapFullRangeThrottle(t, true);
  out[3] = (uint16_t)mapCenteredAxis(y, c, true, 0);
  for (int i = 0; i < 4; i++) out[4 + i] = (s.aux >> i) & 1 ? RC_MAX : RC_MIN;
}
static void coprocChannels(const Pos &s, uint16_t out[8]) {
  btp::RcState st;
  st.pitch = stm32Normalize((uint16_t)stm32Adc(s.pitch, false));
  st.roll = stm32Normalize((uint16_t)stm32Adc(s.roll, false));
  st.throttle = stm32Normalize((uint16_t)stm32Adc(s.thr, true));
  st.yaw = stm32Normalize((uint16_t)stm32Adc(s.yaw, false));
  st.switches = (uint8_t)s.aux;                                     // default AUX map: SW1..SW4 = AUX1..AUX4
  rcmap::map(st, 0, out);
}
static std::vector<uint8_t> airFrame(const uint16_t ch[8]) {        // through the REAL Transmitter
  g_sent.clear(); Transmitter t; t.begin(true); pairUp(t); g_sent.clear();
  for (int i = 0; i < 8; i++) t.setChannel(i, ch[i]);
  t.commit(); t.update();
  return g_sent.empty() ? std::vector<uint8_t>() : g_sent.back().data;
}
static void compare(const char *what, const Pos &s, bool exactExpected) {
  uint16_t a[8], b[8]; txcppChannels(s, a); coprocChannels(s, b);
  std::vector<uint8_t> fa = airFrame(a), fb = airFrame(b);
  if (exactExpected) CHECK(fa == fb && !fa.empty(), "%s: air frames differ  tx.cpp[%u %u %u %u | %u %u %u %u]  coproc[%u %u %u %u | %u %u %u %u]", what,
                           a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7], b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]);
}
static void t_equivalence() {
  g_millis = 0;
  const Pos centre = {0, 0, -1, 0, 0};
  compare("centre / throttle min / AUX low", centre, true);
  const double ends[2] = {-1.0, 1.0};
  for (double e : ends) {
    compare("pitch full", {e, 0, -1, 0, 0}, true);
    compare("roll full", {0, e, -1, 0, 0}, true);
    compare("yaw full", {0, 0, -1, e, 0}, true);
  }
  compare("throttle max", {0, 0, 1, 0, 0}, true);
  compare("all sticks full", {1, -1, 1, 1, 0xF}, true);
  for (unsigned m = 0; m < 16; m++) compare("AUX combination", {0, 0, -1, 0, m}, true);

  // sweep: bounded difference elsewhere (deadzone shaping: tx.cpp 5 % rescaled, STM32 80 counts not rescaled)
  double maxAtt = 0, maxThr = 0, atAtt = 0, atThr = 0; double sumAtt = 0; int nAtt = 0;
  for (int k = -1024; k <= 1024; k++) {
    const double p = k / 1024.0; uint16_t a[8], b[8];
    txcppChannels({p, 0, -1, 0, 0}, a); coprocChannels({p, 0, -1, 0, 0}, b);
    double d = fabs((double)a[0] - b[0]); sumAtt += d; nAtt++; if (d > maxAtt) { maxAtt = d; atAtt = p; }
    txcppChannels({0, 0, p, 0, 0}, a); coprocChannels({0, 0, p, 0, 0}, b);
    d = fabs((double)a[2] - b[2]); if (d > maxThr) { maxThr = d; atThr = p; }
  }
  printf("  sweep: stick axes max |tx.cpp - coprocessor| = %.0f us (at p=%+.2f), mean %.1f us; throttle max = %.0f us (at p=%+.2f)\n",
         maxAtt, atAtt, sumAtt / nAtt, maxThr, atThr);
  CHECK(maxAtt <= 26.0, "stick shaping difference %.0f us exceeds 26 us", maxAtt);
  CHECK(maxThr <= 21.0, "throttle shaping difference %.0f us exceeds 21 us", maxThr);
}

// ---------------- 4: where tx.cpp's latency comes from ----------------
static void t_ema_lag() {
  EmaFilter f; f.update(0.0f); int n63 = -1, n95 = -1;
  for (int i = 1; i <= 200; i++) { float v = f.update(1.0f); if (n63 < 0 && v >= 0.632f) n63 = i; if (n95 < 0 && v >= 0.95f) n95 = i; }
  printf("  tx.cpp EMA (alpha %.2f, 50 Hz): 63%% of a stick step after %d ms, 95%% after %d ms (the coprocessor path has no filter)\n",
         FILTER_ALPHA, n63 * 20, n95 * 20);
  CHECK(n63 * 20 == 140 && n95 * 20 == 380, "EMA step response %d / %d ms", n63 * 20, n95 * 20);
}

int main() {
  t_wire_and_pairing(); t_equivalence(); t_ema_lag();
  printf("verify_vs_txcpp: %d checks, %d failures\n", checks, fails);
  return fails != 0;
}
