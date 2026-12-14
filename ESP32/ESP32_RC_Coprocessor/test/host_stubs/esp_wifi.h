#pragma once
#include "Arduino.h"
enum wifi_second_chan_t { WIFI_SECOND_CHAN_NONE = 0 };
extern int g_lastWifiChannel;                   // last esp_wifi_set_channel() argument
inline int esp_wifi_set_channel(uint8_t c, wifi_second_chan_t) { g_lastWifiChannel = c; return 0; }
