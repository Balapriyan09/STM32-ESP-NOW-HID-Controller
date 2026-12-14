// Host-only stand-ins for the Arduino / ESP32 headers (so the REAL Transmitter.cpp can run on a PC).
#pragma once
#include <cstdint>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <algorithm>
#include <vector>
#define IRAM_ATTR
#ifndef constrain
#define constrain(a, l, h) ((a) < (l) ? (l) : ((a) > (h) ? (h) : (a)))
#endif
extern uint32_t g_millis;                       // the tests drive the clock
inline uint32_t millis() { return g_millis; }
inline uint32_t micros() { return g_millis * 1000u; }
struct HostSerial { int printf(const char *, ...) { return 0; } void println() {} void println(const char *) {} void print(const char *) {} };
static HostSerial Serial;
