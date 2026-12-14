// Logic latency of the FINAL firmware, REAL manager code, simulated clock (1 ms resolution = millis()).
// Measures: time between "UART frame parsed (onFrame)" and "packet handed to the radio (sendChannels)" for every frame.
// This is the delay the FIRMWARE LOGIC adds. It excludes everything physical (see timing_model.py), and it is NOT a
// measurement of ESP32 execution time (that is printed by the device itself: age_us / cost_us / gap_us).
#include <cstdio>
#include <cstring>
#include <vector>
#include <algorithm>
#include "connection_manager.h"
struct Env {};
struct NoBle : BleOps { bool start() override { return false; } StartState startState() override { return StartState::IDLE; }
  void stop() override {} bool stopped() override { return true; } bool connected() override { return false; }
  bool advertising() override { return false; } void ensureAdvertising() override {} void resetReport() override {}
  void sendReport(const HidReport &) override {} };
struct Esp : EspNowOps { bool up = false; uint32_t now = 0; std::vector<std::pair<uint32_t,uint16_t>> sent;
  void configure(uint8_t, uint8_t, uint8_t) override {} bool start() override { up = true; return true; }
  StartState startState() override { return StartState::READY; } void stop() override { up = false; }
  bool stopped() override { return !up; } bool connected() override { return true; } bool advertising() override { return false; }
  void ensureAdvertising() override {} void resetReport() override {} void pump() override {}
  bool sendChannels(const uint16_t c[8], uint32_t) override { sent.push_back({now, c[1]}); return true; } };   // ch1 = roll = frame tag
struct Link : LinkOps { bool send(uint8_t, const uint8_t *, uint8_t) override { return true; } };
static uint32_t s = 7; static uint32_t rnd() { s = s * 1664525u + 1013904223u; return s >> 8; }

static void run(uint8_t hz, bool stall) {
  NoBle ble; Esp esp; Link link; ConnectionManager m(ble, link, &esp); m.begin(0);
  btp::Frame e; e.type = btp::ENTER_ESPNOW_MODE; e.seq = 1; e.len = 3; e.payload[0] = hz; e.payload[1] = 0; e.payload[2] = 0;
  m.onFrame(e, 1); m.service(2);
  const uint32_t period = 1000 / hz; uint8_t seq = 10; uint32_t t = 10;
  std::vector<std::pair<uint32_t,uint16_t>> arr;           // (arrival ms, tag)
  uint16_t tag = 0;
  for (int i = 0; i < 20000; i++) {
    t += period;
    uint32_t a = t + (rnd() % 2);                          // +-1 ms scheduling jitter (1 FreeRTOS tick)
    esp.now = a;
    if (stall && (i % 50) == 25) {                         // loop stalls for 3 periods; 3 frames physically arrive meanwhile
      const uint32_t resume = a + 3 * period;              // the loop runs again here: poll parses all 3, then service()
      esp.now = resume;
      for (uint32_t k = 0; k < 3; k++) {
        btp::Frame f; f.type = btp::RC_CHANNELS; f.seq = seq++; f.len = 14; ++tag;
        int16_t r = (int16_t)((tag % 1000) * 2 - 1000); f.payload[0] = (uint8_t)(r & 0xFF); f.payload[1] = (uint8_t)((uint16_t)r >> 8); f.payload[13] = 1;
        arr.push_back({a + k * period, tag}); m.onFrame(f, resume);
      }
      m.service(resume); t = resume; continue;
    }
    btp::Frame f; f.type = btp::RC_CHANNELS; f.seq = seq++; f.len = 14; ++tag;
    int16_t r = (int16_t)((tag % 1000) * 2 - 1000); f.payload[0] = (uint8_t)(r & 0xFF); f.payload[1] = (uint8_t)((uint16_t)r >> 8); f.payload[13] = 1;
    arr.push_back({a, tag}); m.onFrame(f, a); m.service(a);
  }
  // EVENT latency: for every arriving frame, the time until the next packet leaves the ESP32 (it carries that frame's data or newer).
  std::vector<uint32_t> d; std::vector<uint32_t> ts; for (auto &y : esp.sent) ts.push_back(y.first);
  size_t dropped = arr.size() - esp.sent.size();
  for (auto &x : arr) { auto it = std::lower_bound(ts.begin(), ts.end(), x.first); if (it != ts.end()) d.push_back(*it - x.first); }
  std::sort(d.begin(), d.end()); double sum = 0; for (auto v : d) sum += v;
  std::printf("%3u Hz %-22s frames=%zu sent=%zu superseded(not sent)=%zu  EVENT latency in firmware logic, ms: min=%u mean=%.2f max=%u\n",
              hz, stall ? "(with 3-frame stalls)" : "(normal)", arr.size(), esp.sent.size(), dropped, d.front(), sum / d.size(), d.back());
}
int main() { for (uint8_t hz : {200, 100, 50}) { run(hz, false); run(hz, true); } return 0; }
