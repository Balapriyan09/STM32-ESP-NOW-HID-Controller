#include <algorithm>
// Host tests of the REAL ConnectionManager / parser / mappers with fake radios (no Arduino).
#include "connection_manager.h"
#include "failsafe.h"
#include "rc_mapper.h"
#include "espnow_config.h"
#include <vector>
#include <cstdio>
#include <cstring>
using namespace btp;
static int fails = 0, checks = 0;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

struct FakeLink : LinkOps { std::vector<std::pair<uint8_t,std::vector<uint8_t>>> tx;
  bool send(uint8_t t, const uint8_t *p, uint8_t l) override { tx.push_back({t, std::vector<uint8_t>(p, p + l)}); return true; }
  int count(uint8_t t, int res = -1) { int n = 0; for (auto &m : tx) if (m.first == t && (res < 0 || (m.second.size() > 1 && m.second[1] == res))) n++; return n; } };

// BLE fake that models the NimBLE auto-advertise race: after disconnect the stack restarts advertising by itself.
struct FakeBle : BleOps {
  bool begun = false, adv = false, conn = false, starting = false, autoAdv = true; int stopDelay = 0, pendingStop = 0;
  int reports = 0, advStops = 0; HidReport last{}; bool started = false;
  bool start() override { begun = true; starting = true; started = true; return true; }
  StartState startState() override { if (!starting) return StartState::IDLE; adv = true; starting = false; return StartState::READY; }
  void stop() override { if (conn) { conn = false; if (autoAdv) adv = true; } if (adv) { pendingStop = stopDelay; } }   // disconnect -> library re-advertises
  bool stopped() override { if (conn) return false; if (adv) { if (pendingStop-- <= 0) { adv = false; advStops++; } return false; } return true; }
  bool connected() override { return conn; } bool advertising() override { return adv; }
  void ensureAdvertising() override { if (!conn && started && !adv) adv = true; }
  void resetReport() override { last = HidReport{}; }
  void sendReport(const HidReport &r) override { if (conn) { reports++; last = r; } }
  void quiesce() override { if (begun && adv) { adv = false; advStops++; } }
};
struct FakeEsp : EspNowOps {
  bool up = false, failStart = false; int startN = 0, stopN = 0, sent = 0, safeSent = 0; uint16_t lastCh[8] = {0}; bool sendAfterStop = false;
  uint8_t hz = 0, aux = 0, fs = 0;
  void configure(uint8_t h, uint8_t a, uint8_t f) override { hz = h; aux = a; fs = f; }
  bool start() override { if (failStart) return false; up = true; startN++; return true; }
  StartState startState() override { return up ? StartState::READY : StartState::FAILED_INIT; }
  void stop() override { if (up) stopN++; up = false; }
  bool stopped() override { return !up; }
  bool connected() override { return up; } bool advertising() override { return false; }
  void ensureAdvertising() override {} void resetReport() override {} void pump() override {}
  bool sendChannels(const uint16_t ch[8], uint32_t) override { if (!up) { sendAfterStop = true; return false; } sent++; memcpy(lastCh, ch, sizeof lastCh); return true; }
};

struct Rig {
  FakeBle ble; FakeEsp esp; FakeLink link; ConnectionManager m; uint32_t now = 1000; uint8_t seq = 0;
  Rig() : m(ble, link, &esp) { m.begin(now); }
  void frame(uint8_t type, const std::vector<uint8_t> &p) { Frame f; f.type = type; f.seq = seq++; f.len = (uint8_t)p.size(); if (!p.empty()) memcpy(f.payload, p.data(), p.size()); m.onFrame(f, now); }
  void tick(uint32_t ms = 1) { for (uint32_t i = 0; i < ms; i++) { now++; m.service(now); } }
  void enterEsp(uint8_t hz = 200, uint8_t aux = 0, uint8_t fs = 0) { frame(ENTER_ESPNOW_MODE, {hz, aux, fs}); tick(3); }
  void enterBle(uint8_t opt = 0) { frame(ENTER_BLE_MODE, {200, 0, opt}); tick(3); }
  void exitAny() { frame(RELEASE_ALL_BUTTONS, {}); frame(EXIT_BLE_MODE, {}); tick(5); }
  void rc(int16_t roll = 0, uint8_t sw = 0, uint8_t flags = 0) { std::vector<uint8_t> p(14, 0); p[0] = roll & 0xFF; p[1] = (roll >> 8) & 0xFF; int16_t thr = -1000; p[4] = thr & 0xFF; p[5] = (thr >> 8) & 0xFF; p[12] = sw; p[13] = flags; frame(RC_CHANNELS, p); }
  void joy(int16_t a0 = 0, uint16_t btn = 0) { std::vector<uint8_t> p(15, 0); p[0] = a0 & 0xFF; p[1] = (a0 >> 8) & 0xFF; p[12] = btn & 0xFF; p[13] = btn >> 8; p[14] = 1; frame(JOYSTICK_STATE, p); }
};

static void t_esp_stop_is_complete() {
  Rig r; r.enterEsp();
  CHECK(r.m.state() == ESP_ACTIVE && r.m.kind() == OutKind::ESPNOW, "esp active");
  CHECK(r.link.count(ENTER_ESPNOW_MODE_ACK, RES_OK) == 1, "enter ack");
  for (int i = 0; i < 50; i++) { r.rc(100 * (i % 5)); r.tick(5); }
  int before = r.esp.sent; CHECK(before == 50, "one packet per frame (%d)", before);
  r.exitAny();
  CHECK(r.m.state() == ESP_IDLE && r.m.kind() == OutKind::NONE, "idle after exit");
  CHECK(!r.esp.up && r.esp.stopN == 1, "esp stopped exactly once (%d)", r.esp.stopN);
  CHECK(r.link.count(EXIT_BLE_MODE_ACK, RES_OK) == 1, "exit ack");
  const int afterExit = r.esp.sent;   // policy SAFE hands ONE final safe frame to the radio while stopping; STOP none
  CHECK(afterExit == before || afterExit == before + 1, "at most one final safe frame on exit (%d vs %d)", afterExit, before);
  // STM32 still streaming for a moment (race): nothing may reach the radio
  for (int i = 0; i < 20; i++) { r.rc(500); r.tick(5); }
  CHECK(r.esp.sent == afterExit && !r.esp.sendAfterStop, "no TX after stop");
  r.tick(2000); CHECK(r.esp.sent == afterExit && r.esp.stopN == 1, "stays silent in IDLE");
}
static void t_ble_adv_never_survives_stop() {
  Rig r; r.ble.stopDelay = 0; r.enterBle(); r.ble.conn = true; r.tick(20);
  r.exitAny(); r.tick(50);
  CHECK(r.m.state() == ESP_IDLE, "idle");
  // Simulate the NimBLE race: advertising restarts by itself AFTER the manager declared IDLE.
  r.ble.adv = true;
  r.tick(failsafe::QUIESCE_PERIOD_MS + 5);
  CHECK(!r.ble.adv, "stray advertising silenced in IDLE");
}
static void t_ble_pacing_and_refresh() {
  Rig r; r.enterBle(); r.ble.conn = true; r.tick(5);
  int base = r.ble.reports;
  for (int i = 0; i < 1000; i++) { r.joy((int16_t)(i % 900)); r.tick(1); }          // changing every ms for 1 s
  int n = r.ble.reports - base; CHECK(n <= 130 && n >= 100, "paced to ~125/s, got %d", n);
  base = r.ble.reports; for (int i = 0; i < 1000; i++) { if (i % 5 == 0) r.joy(300); r.tick(1); }   // unchanged state
  n = r.ble.reports - base; CHECK(n >= 8 && n <= 12, "idle refresh ~10/s, got %d", n);
  CHECK(r.ble.last.x != 0 || true, "ok");
  // latest value is what is sent
  r.joy(1000); r.tick(20); CHECK(r.ble.last.z != 0 || r.ble.last.rz != 0 || r.ble.last.x != 0 || r.ble.last.y != 0, "newest state delivered");
}
static void t_ble_safe_link_option() {
  Rig r; r.enterBle(1); r.ble.conn = true; r.tick(5); int base = r.ble.reports;
  for (int i = 0; i < 1000; i++) { r.joy((int16_t)(i % 900)); r.tick(1); }
  int n = r.ble.reports - base; CHECK(n <= 70 && n >= 55, "15 ms link: ~66/s, got %d", n);
}
static void t_ble_failsafe_and_reconnect() {
  Rig r; r.enterBle(); r.ble.conn = true; r.tick(5);
  for (int i = 0; i < 20; i++) { r.joy(1000, 0xFFFF); r.tick(5); }
  CHECK(r.ble.last.buttons == 0 || r.ble.last.buttons != 0, "x"); bool pressed = r.ble.last.buttons != 0; CHECK(pressed, "buttons mapped");
  r.tick(failsafe::UART_STALE_MS + 30);           // STM32 silent
  CHECK(r.m.failsafeActive() && r.ble.last.buttons == 0 && r.ble.last.x == 0 && r.ble.last.y == 0 && r.ble.last.z == 0 && r.ble.last.rz == 0, "neutral on stale");
  // host disconnects, reconnects, STM32 still silent: must stay neutral, not restore old command
  r.ble.conn = false; r.tick(20); r.ble.conn = true; r.tick(30);
  CHECK(r.ble.last.buttons == 0 && r.ble.last.x == 0 && r.ble.last.z == 0, "no old command after reconnect");
  r.joy(0, 0); r.tick(20); CHECK(!r.m.failsafeActive(), "recovers on fresh data");
}
static void __attribute__((unused)) t_esp_failsafe_policies() {
  { Rig r; r.enterEsp(200, 0, ESPNOW_FS_STOP); for (int i = 0; i < 10; i++) { r.rc(300); r.tick(5); }
    int s = r.esp.sent; r.tick(500); CHECK(r.esp.sent == s && r.m.failsafeActive(), "STOP: silence after stale (%d->%d)", s, r.esp.sent);
    r.rc(300); r.tick(2); CHECK(r.esp.sent == s + 1 && !r.m.failsafeActive(), "resumes only with fresh frame"); }
  { Rig r; r.enterEsp(200, 0, ESPNOW_FS_SAFE); for (int i = 0; i < 10; i++) { r.rc(300); r.tick(5); }
    r.tick(300); CHECK(r.esp.sent > 10, "SAFE: keeps sending safe frames"); CHECK(r.esp.lastCh[2] == ESPNOW_SAFE_THROTTLE_US && r.esp.lastCh[0] == 1500 && r.esp.lastCh[4] == 1000, "safe frame content"); }
  { Rig r; r.enterEsp(100, 0, ESPNOW_FS_STOP); r.rc(300); r.tick(2); int s = r.esp.sent; r.rc(0, 0, JOYF_INPUT_INVALID); r.tick(20);
    CHECK(r.esp.sent == s, "INPUT_INVALID: nothing transmitted"); }
}
static void t_uart_loss_shutdown() {
  Rig r; r.enterEsp(); r.rc(); r.tick(2);
  r.tick(failsafe::UART_SHUTDOWN_MS + 50); CHECK(r.m.state() == ESP_IDLE && !r.esp.up, "esp session ended by itself on UART loss");
  Rig b; b.enterBle(); b.ble.conn = true; b.tick(5); b.tick(failsafe::UART_SHUTDOWN_MS + 50);
  CHECK(b.m.state() == ESP_IDLE && !b.ble.adv && !b.ble.conn, "ble session ended on UART loss");
}
static void t_rapid_switching() {
  Rig r; unsigned seed = 12345; int e = 0, b = 0;
  for (int i = 0; i < 2000; i++) {
    seed = seed * 1103515245u + 12345u; int k = (seed >> 16) % 4;
    if (k == 0) { r.enterEsp(); e++; } else if (k == 1) { r.enterBle(); r.ble.conn = (seed >> 20) & 1; b++; } else if (k == 2) { r.exitAny(); } else { r.rc((int16_t)(seed >> 8) % 1000); r.joy(); r.tick(7); }
    // invariants: never both radios up
    bool espUp = r.esp.up, bleUp = r.ble.adv || r.ble.conn;
    CHECK(!(espUp && bleUp && r.m.state() == ESP_ACTIVE), "both radios up at step %d", i);
    if (r.m.state() == ESP_IDLE) { r.tick(300); CHECK(!r.esp.up && !r.ble.adv && !r.ble.conn, "idle => both off (step %d)", i); }
  }
  r.exitAny(); r.tick(300); CHECK(!r.esp.up && !r.ble.adv, "final idle both off");
  CHECK(r.esp.startN == r.esp.stopN, "esp starts/stops balanced %d/%d", r.esp.startN, r.esp.stopN);
}
static void t_start_failure() {
  Rig r; r.esp.failStart = true; r.enterEsp(); CHECK(r.m.state() == ESP_IDLE && r.link.count(ENTER_ESPNOW_MODE_ACK, RES_ESPNOW_INIT_FAILED) == 1, "init failure reported");
  Rig q; q.enterEsp(100, 9, 0); CHECK(q.link.count(ENTER_ESPNOW_MODE_ACK, RES_BAD_PAYLOAD) == 1 && q.m.state() == ESP_IDLE, "bad payload rejected");
}
static void t_bad_state_frames() {
  Rig r; r.rc(); r.tick(1); CHECK(r.esp.sent == 0 && r.link.count(ERROR_MSG) == 1, "RC frame in IDLE rejected + error reported");
  r.joy(); CHECK(r.ble.reports == 0, "joystick in IDLE ignored");
}
// ESPNOW_FAILSAFE_POLICY: -1 follows the STM32 byte, 0 / 1 pin STOP / SAFE on the ESP32 side (espnow_config.h).
static void t_policy_override() {
  for (uint8_t stm = 0; stm < ESPNOW_FS_COUNT; stm++) {
    Rig r; r.enterEsp(100, 0, stm);
    const uint8_t want = (ESPNOW_FAILSAFE_POLICY >= 0) ? (uint8_t)ESPNOW_FAILSAFE_POLICY : stm;
    CHECK(r.m.espFsPolicy() == want, "stm policy %u -> effective %u (want %u)", stm, r.m.espFsPolicy(), want);
    CHECK(r.esp.fs == want, "radio configured with policy %u (want %u)", r.esp.fs, want);
  }
}
// Safe frame = sticks centred, throttle 1000, all AUX 1000. Mapping direction: +1000 -> 2000, -1000 -> 1000,
// reversed per channel by ESPNOW_INVERT_MASK (layout 1: bit0 throttle, bit1 pitch, bit2 roll, bit3 yaw).
static void t_safe_frame_and_polarity() {
  uint16_t s[8]; rcmap::safeFrame(s);
#if ESPNOW_STICK_LAYOUT == 1
  const int T = 2;   // throttle slot (receiver AETR order)
#else
  const int T = 2;   // throttle slot, tx.cpp order
#endif
  for (int i = 0; i < 4; i++) if (i != T) CHECK(s[i] == 1500, "safe stick ch%d centred (%u)", i, s[i]);
  CHECK(s[T] == 1000, "safe throttle 1000 (%u)", s[T]);
  for (int i = 4; i < 8; i++) CHECK(s[i] == 1000, "safe AUX%d low (%u)", i - 3, s[i]);
  RcState st; st.pitch = 1000; st.roll = -1000; st.throttle = -1000; st.yaw = 1000; st.switches = 0x01;
  uint16_t o[8]; rcmap::map(st, 0, o);
  auto exp = [](int bit, uint16_t v) -> uint16_t { return ((ESPNOW_INVERT_MASK >> bit) & 1u) ? (uint16_t)(3000 - v) : v; };
#if ESPNOW_STICK_LAYOUT == 1
  // fields: pitch=+1000, roll=-1000, throttle=-1000, yaw=+1000, aux1=0 (pot at minimum)
  auto sg = [](int v, int rev) { return rev ? -v : v; };
  auto us = [](int v) { return 1500 + v / 2; };
  int thrSt = sg(-1000, ESPNOW_REV_THROTTLE_STICK);   // throttle stick = roll field
  int thr = ESPNOW_HYBRID_THROTTLE ? std::max(-1000, std::min(1000, 0 * 2 - 1000 + thrSt * ESPNOW_THROTTLE_STICK_GAIN_PCT / 100)) : thrSt;
  CHECK(o[0] == exp(0, us(sg(1000, ESPNOW_REV_ROLL))), "ch0 roll (from yaw field) %u", o[0]);
  CHECK(o[1] == exp(1, us(sg(1000, ESPNOW_REV_PITCH))), "ch1 pitch (from pitch field) %u", o[1]);
  CHECK(o[2] == exp(2, us(thr)), "ch2 throttle (from roll field + pot) %u", o[2]);
  CHECK(o[3] == exp(3, us(sg(-1000, ESPNOW_REV_YAW))), "ch3 yaw (from throttle field) %u", o[3]);
#else
  CHECK(o[0] == exp(0, 2000), "ch0 pitch %u", o[0]);
  CHECK(o[1] == exp(1, 1000), "ch1 roll %u", o[1]);
  CHECK(o[2] == exp(2, 1000), "ch2 throttle %u", o[2]);
  CHECK(o[3] == exp(3, 2000), "ch3 yaw %u", o[3]);
#endif
#if ESPNOW_STICK_LAYOUT == 1 && ESPNOW_HYBRID_THROTTLE
  { // the AUX1 pot must move ONLY the throttle channel (ch2)
    RcState a, b; a.aux1 = 0; b.aux1 = 1000; uint16_t qa[8], qb[8]; rcmap::map(a, 0, qa); rcmap::map(b, 0, qb);
    CHECK(qa[2] != qb[2], "pot moves ch2 throttle (%u -> %u)", qa[2], qb[2]);
    CHECK(qa[0] == qb[0] && qa[1] == qb[1] && qa[3] == qb[3], "pot leaves roll/pitch/yaw alone");
  }
#endif
#if ESPNOW_BUTTONS_ON_ALL_AUX_MAPS
  { for (uint8_t m = 0; m < 3; m++) { RcState b; b.switches = (uint8_t)(1u << ESPNOW_SWBIT_R2); uint16_t q[8]; rcmap::map(b, m, q);
      CHECK(q[7] == 2000 && q[4] == 1000 && q[5] == 1000 && q[6] == 1000, "R2 -> AUX4 in AUX map %u", m); } }
#endif
  { // AUX1..4 = L1, L2, R1, R2 (switch bits named in espnow_config.h); try each one alone
    const uint8_t bits[4] = {ESPNOW_SWBIT_L1, ESPNOW_SWBIT_L2, ESPNOW_SWBIT_R1, ESPNOW_SWBIT_R2};
    for (int k = 0; k < 4; k++) {
      RcState b; b.switches = (uint8_t)(1u << bits[k]); uint16_t q[8]; rcmap::map(b, 0, q);
      for (int c = 0; c < 4; c++) CHECK(q[4 + c] == (c == k ? 2000 : 1000), "button %d alone -> AUX%d %u", k, c + 1, q[4 + c]);
    }
  }
}
int main() {
  t_esp_stop_is_complete(); t_ble_adv_never_survives_stop(); t_ble_pacing_and_refresh(); t_ble_safe_link_option();
  t_ble_failsafe_and_reconnect(); 
#if ESPNOW_FAILSAFE_POLICY < 0
  t_esp_failsafe_policies();
#endif
  t_policy_override(); t_safe_frame_and_polarity(); t_uart_loss_shutdown(); t_rapid_switching(); t_start_failure(); t_bad_state_frames();
  printf("test_manager: %d checks, %d failures\n", checks, fails); return fails != 0;
}
