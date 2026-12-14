// Stand-in for the ESP-NOW driver (native transport). Mimics the driver rules that matter here: a peer must be registered
// (with a valid interface) before esp_now_send() to it succeeds; the receive callback has the core 2.x signature.
#pragma once
#include "host_capture.h"
typedef int esp_err_t;
enum { ESP_OK = 0, ESP_FAIL = -1, ESP_ERR_ESPNOW_NOT_FOUND = 0x3069, ESP_ERR_ESPNOW_IF = 0x306C };
enum { WIFI_IF_STA = 0, WIFI_IF_AP = 1 };
struct esp_now_peer_info_t { uint8_t peer_addr[6]; uint8_t channel; int ifidx; bool encrypt; };
struct esp_now_recv_info_t { uint8_t *src_addr; uint8_t *des_addr; void *rx_ctrl; };   // core 3.x / IDF 5
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
typedef void (*esp_now_recv_cb_t)(const esp_now_recv_info_t *info, const uint8_t *data, int len);
#else
typedef void (*esp_now_recv_cb_t)(const uint8_t *mac, const uint8_t *data, int len);   // core 2.x / IDF 4.4
#endif
extern esp_now_recv_cb_t g_nativeCb;
extern bool g_nativeInit;
extern std::vector<esp_now_peer_info_t> g_peers;
extern bool g_failAddPeer;                       // test switch: esp_now_add_peer() fails
inline esp_err_t esp_now_init() { g_nativeInit = true; return ESP_OK; }
inline esp_err_t esp_now_deinit() { g_nativeInit = false; g_peers.clear(); return ESP_OK; }
inline esp_err_t esp_now_register_recv_cb(esp_now_recv_cb_t cb) { g_nativeCb = cb; return g_nativeInit ? ESP_OK : ESP_FAIL; }
inline esp_err_t esp_now_unregister_recv_cb() { g_nativeCb = nullptr; return ESP_OK; }
inline bool esp_now_is_peer_exist(const uint8_t *mac) { for (auto &p : g_peers) if (!memcmp(p.peer_addr, mac, 6)) return true; return false; }
inline esp_err_t esp_now_add_peer(const esp_now_peer_info_t *p) {
  if (g_failAddPeer) return ESP_ERR_ESPNOW_IF;
  if (p->ifidx != WIFI_IF_AP && p->ifidx != WIFI_IF_STA) return ESP_ERR_ESPNOW_IF;
  g_peers.push_back(*p); return ESP_OK;
}
inline esp_err_t esp_now_send(const uint8_t *mac, const uint8_t *d, size_t n) {
  if (!esp_now_is_peer_exist(mac)) return ESP_ERR_ESPNOW_NOT_FOUND;   // the real driver refuses unregistered peers
  HostFrame f; memcpy(f.mac, mac, 6); f.data.assign(d, d + n); g_sent.push_back(f); return ESP_OK;
}
