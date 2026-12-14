// Shared capture buffers of the host radio stand-ins (WifiEspNow.h and esp_now.h).
#pragma once
#include "Arduino.h"
struct HostFrame { uint8_t mac[6]; std::vector<uint8_t> data; };
extern std::vector<HostFrame> g_sent;           // every frame the Transmitter handed to the radio
