// trace_regression.cpp - differential test. Drives the REAL ConnectionManager (BLE gamepad + ESP-NOW + link) with a long
// deterministic random scenario and prints EVERYTHING it does to the radios and to the STM32 link. Build it against two
// source trees (e.g. the original and the modified one) and compare the output byte for byte: identical = the change
// did not alter behaviour for that scenario, BLE gamepad mode included.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include "connection_manager.h"
using namespace btp;
static uint32_t rs = 1;
static uint32_t rnd() { rs = rs * 1664525u + 1013904223u; return rs >> 8; }

struct TLink : LinkOps {
  bool send(uint8_t t, const uint8_t *p, uint8_t l) override { printf("LINK %02X %u:", t, l); for (uint8_t i = 0; i < l; i++) printf(" %02X", p[i]); printf("\n"); return true; }
};
struct TBle : BleOps {
  bool adv = false, conn = false, starting = false, begun = false, started = false;
  bool start() override { printf("BLE start\n"); begun = started = starting = true; return true; }
  StartState startState() override { if (!starting) return StartState::IDLE; adv = true; starting = false; return StartState::READY; }
  void stop() override { printf("BLE stop\n"); if (conn) { conn = false; adv = true; } }
  bool stopped() override { if (conn) return false; if (adv) { adv = false; printf("BLE adv off\n"); return false; } return true; }
  bool connected() override { return conn; } bool advertising() override { return adv; }
  void ensureAdvertising() override { if (!conn && started && !adv) { adv = true; printf("BLE adv on\n"); } }
  void resetReport() override { printf("BLE reset\n"); }
  void sendReport(const HidReport &r) override { if (conn) printf("BLE report %d %d %d %d %d %d %04X\n", r.x, r.y, r.z, r.rx, r.ry, r.rz, r.buttons); }
  void quiesce() override { if (begun && adv) { adv = false; printf("BLE quiesce\n"); } }
};
struct TEsp : EspNowOps {
  bool up = false;
  void configure(uint8_t h, uint8_t a, uint8_t f) override { printf("ESP cfg %u %u %u\n", h, a, f); }
  bool start() override { up = true; printf("ESP start\n"); return true; }
  StartState startState() override { return up ? StartState::READY : StartState::FAILED_INIT; }
  void stop() override { if (up) printf("ESP stop\n"); up = false; }
  bool stopped() override { return !up; }
  bool connected() override { return up; } bool advertising() override { return false; }
  void ensureAdvertising() override {} void resetReport() override {} void pump() override {}
  bool sendChannels(const uint16_t c[8], uint32_t) override { if (!up) { printf("ESP send-after-stop\n"); return false; } printf("ESP send %u %u %u %u %u %u %u %u\n", c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7]); return true; }
};

int main(int argc, char **argv) {
  rs = argc > 1 ? (uint32_t)atoi(argv[1]) : 1;
  const int steps = argc > 2 ? atoi(argv[2]) : 40000;
  TBle ble; TEsp esp; TLink link; ConnectionManager m(ble, link, &esp);
  uint32_t now = 1000; uint8_t seq = 0; m.begin(now);
  auto frame = [&](uint8_t type, std::vector<uint8_t> p) {
    Frame f; f.type = type; f.seq = seq++; f.len = (uint8_t)p.size(); if (!p.empty()) memcpy(f.payload, p.data(), p.size()); m.onFrame(f, now);
  };
  auto rbytes = [&](size_t n) { std::vector<uint8_t> v(n); for (auto &b : v) b = (uint8_t)rnd(); return v; };
  for (int i = 0; i < steps; i++) {
    uint32_t r = rnd() % 1000;
    if (r < 12) frame(ENTER_BLE_MODE, {(uint8_t)(50 + rnd() % 160), 0, (uint8_t)(rnd() % 2)});
    else if (r < 24) frame(ENTER_ESPNOW_MODE, {(uint8_t)(50 + rnd() % 160), (uint8_t)(rnd() % 4), (uint8_t)(rnd() % 3)});
    else if (r < 36) { if (rnd() % 2) frame(RELEASE_ALL_BUTTONS, {}); frame(EXIT_BLE_MODE, {}); }
    else if (r < 450) { std::vector<uint8_t> p = rbytes(15); if (rnd() % 4) { p[14] = 1; for (int k : {0, 2, 4, 6, 8, 10}) { p[k + 1] = (uint8_t)((int8_t)(rnd() % 8) - 4); } } frame(JOYSTICK_STATE, p); }
    else if (r < 800) { std::vector<uint8_t> p = rbytes(14); if (rnd() % 4) { for (int k : {0, 2, 4, 6}) p[k + 1] = (uint8_t)((int8_t)(rnd() % 8) - 4); p[13] = (uint8_t)(rnd() % 3 == 0 ? rnd() % 4 : 0); } frame(RC_CHANNELS, p); }
    else if (r < 870) { if (rnd() % 2) ble.conn = !ble.conn; printf("BLE conn=%d\n", ble.conn); }
    now += 1 + rnd() % 8; if (rnd() % 400 == 0) now += 80 + rnd() % 400;     // UART stalls
    m.service(now);
    printf("T%u s=%u k=%d fs=%d\n", now, m.state(), (int)m.kind(), (int)m.failsafeActive());
  }
  return 0;
}
