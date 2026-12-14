#pragma once
#include "Arduino.h"
struct HostWiFi { bool softAP(const char *, const char *, int, int) { return true; } };
static HostWiFi WiFi;
