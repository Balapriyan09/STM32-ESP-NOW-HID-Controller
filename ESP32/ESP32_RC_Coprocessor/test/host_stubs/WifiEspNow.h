// Capturing stand-in for yoursunny/WifiEspNow (legacy transport, ESPNOW_USE_NATIVE 0).
#pragma once
#include "host_capture.h"
#define WIFIESPNOW_ALEN 6
typedef void (*WifiEspNowRxCb)(const uint8_t mac[WIFIESPNOW_ALEN], const uint8_t *buf, size_t count, void *arg);
extern WifiEspNowRxCb g_rxCb;
extern void *g_rxArg;
struct HostEspNow {
  bool begin() { return true; }
  void end() {}
  void onReceive(WifiEspNowRxCb cb, void *arg) { g_rxCb = cb; g_rxArg = arg; }
  bool addPeer(const uint8_t *) { return true; }
  bool send(const uint8_t *mac, const uint8_t *buf, size_t n) { HostFrame f; memcpy(f.mac, mac, 6); f.data.assign(buf, buf + n); g_sent.push_back(f); return true; }
};
static HostEspNow WifiEspNow;
