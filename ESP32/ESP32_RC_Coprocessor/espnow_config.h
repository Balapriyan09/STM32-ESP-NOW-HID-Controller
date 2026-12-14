// espnow_config.h - every ESP-NOW tunable of the ESP32 side in one place. Header only, no Arduino dependency.
#pragma once
#include <stdint.h>

// Optional per-channel reversal of ch0..ch3 (bit n = channel n; layout 1: ch0 roll, ch1 pitch, ch2 throttle, ch3 yaw). Default 0: the STM32 already applies the user's
// reverse / trim / endpoint settings (Control_State), so reversing here would apply them twice.
// tx.cpp's invert=true flags compensated its RAW ADC wiring and are intentionally NOT copied.
#ifndef ESPNOW_INVERT_MASK
#define ESPNOW_INVERT_MASK 0u
#endif

// --- stick layout (ESP-NOW only) -----------------------------------------------------------------------------------
// The STM32 sends RcState fields in the order roll, pitch, throttle, yaw; which PHYSICAL stick feeds each field is
// decided on the STM32. Field -> physical stick as observed: left Y = pitch field, left X = throttle field,
// right X = yaw field, right Y = roll field.
// ESPNOW_STICK_LAYOUT 1 (DEFAULT) routes them to the channels like this (rev. 4: throttle, roll and pitch moved
// one slot; each stick keeps its physical position, only the OUTPUT CHANNEL SLOT changed):
//     ch0 roll     <- right X field   (RcState.yaw)
//     ch1 pitch    <- left Y  field   (RcState.pitch)
//     ch2 throttle <- right Y field   (RcState.roll)     + AUX1 pot (hybrid)   <- the receiver's THROTTLE channel
//     ch3 yaw      <- left X  field   (RcState.throttle)
// (rev. 5: the pot had ended up on ch0 = the receiver's ROLL; the hybrid is back on ch2 = throttle.)
// ESPNOW_STICK_LAYOUT 0 = old behaviour: fields passed straight through (used by the tx.cpp comparison tests).
#ifndef ESPNOW_STICK_LAYOUT
#define ESPNOW_STICK_LAYOUT 1
#endif
// Direction of each channel in layout 1 (1 = reversed, 0 = as received). For throttle only the STICK part is reversed;
// the AUX1 pot keeps its natural direction (pot up = more throttle). Flip a flag if one axis feels backwards.
#ifndef ESPNOW_REV_PITCH
#define ESPNOW_REV_PITCH 1
#endif
#ifndef ESPNOW_REV_ROLL
#define ESPNOW_REV_ROLL 1
#endif
#ifndef ESPNOW_REV_THROTTLE_STICK
#define ESPNOW_REV_THROTTLE_STICK 1
#endif
#ifndef ESPNOW_REV_YAW
#define ESPNOW_REV_YAW 1      // +X and -X swapped
#endif
// Hybrid throttle (layout 1 only): throttle = AUX1 pot (0..1000 -> -1000..+1000) + throttle stick * GAIN / 100, clamped.
// The pot sets the level, the spring-centred stick trims around it. 0 disables the hybrid (stick alone).
#ifndef ESPNOW_HYBRID_THROTTLE
#define ESPNOW_HYBRID_THROTTLE 1
#endif
#ifndef ESPNOW_THROTTLE_STICK_GAIN_PCT
#define ESPNOW_THROTTLE_STICK_GAIN_PCT 50
#endif
// AUX channels ch4..ch7 (default AUX map = AUX_SW1_4) are the four trigger buttons, in this order:
//     ch4 = L1,  ch5 = L2,  ch6 = R1,  ch7 = R2          (1000 = released, 2000 = pressed)
// The ESP32 receives NO button information in ESP-NOW mode (JOYSTICK_STATE is only accepted in BLE mode); it only gets
// RcState.switches (SW1..SW8 = bit 0..7) inside RC_CHANNELS. So the STM32 must set these four bits in that byte.
// If your STM32 firmware uses other bit positions, change ONLY these four constants.
// !! The default bits 0..3 are a GUESS (= SW1..SW4). The serial line prints "sw=0xNN" (the raw switches byte): press
// !! L1, then L2, R1, R2 one at a time and note which bit of sw changes (0x01 = bit0, 0x02 = bit1, 0x04 = bit2 ...).
#ifndef ESPNOW_SWBIT_L1
#define ESPNOW_SWBIT_L1 0
#endif
#ifndef ESPNOW_SWBIT_L2
#define ESPNOW_SWBIT_L2 1
#endif
#ifndef ESPNOW_SWBIT_R1
#define ESPNOW_SWBIT_R1 2
#endif
#ifndef ESPNOW_SWBIT_R2
#define ESPNOW_SWBIT_R2 3
#endif
// 1 (default) = ch4..ch7 are ALWAYS L1/L2/R1/R2, whatever AUX map the STM32 menu sent in ENTER_ESPNOW_MODE (before, the
// buttons only applied to map 0, so a menu set to SW5-8 or POT+SW silently ignored them). 0 = honour the STM32 map.
#ifndef ESPNOW_BUTTONS_ON_ALL_AUX_MAPS
#define ESPNOW_BUTTONS_ON_ALL_AUX_MAPS 1
#endif
// Which switch bit feeds each AUX channel (order ch4..ch7). Derived from the four constants above.
#ifndef ESPNOW_AUX_BIT_CH4
#define ESPNOW_AUX_BIT_CH4 ESPNOW_SWBIT_L1   // AUX1 <- L1
#endif
#ifndef ESPNOW_AUX_BIT_CH5
#define ESPNOW_AUX_BIT_CH5 ESPNOW_SWBIT_L2   // AUX2 <- L2
#endif
#ifndef ESPNOW_AUX_BIT_CH6
#define ESPNOW_AUX_BIT_CH6 ESPNOW_SWBIT_R1   // AUX3 <- R1
#endif
#ifndef ESPNOW_AUX_BIT_CH7
#define ESPNOW_AUX_BIT_CH7 ESPNOW_SWBIT_R2   // AUX4 <- R2
#endif

// Failsafe frame sent when the STM32 UART goes silent / reports invalid inputs AND the STM32 failsafe policy is
// SAFE_VALUES: sticks centred, throttle minimum, every AUX low. (With the default STOP_TX policy nothing is sent.)
#ifndef ESPNOW_SAFE_THROTTLE_US
#define ESPNOW_SAFE_THROTTLE_US 1000
#endif

// --- latency levers (all default to "do not touch the library / radio") ---------------------------------------------
// 1 = esp_wifi_set_ps(WIFI_PS_NONE) after the library started: modem sleep can delay a TX by a beacon interval. Harmless
//     in AP mode (the library's mode), decisive if a build ever runs ESP-NOW from STA mode.
#ifndef ESPNOW_DISABLE_WIFI_PS
#define ESPNOW_DISABLE_WIFI_PS 1
#endif
// ESP-NOW air rate in Mbit/s (0 = leave the library / IDF default, which is 1 Mbit/s 802.11b). A higher rate shortens the
// on-air time of every packet (roughly 0.5-0.8 ms at 1 Mbit/s -> ~0.1 ms at 24 Mbit/s) but costs range / sensitivity, and
// the ESP-FC receiver must be able to decode it. Supported: 0, 6, 12, 24. OFF until it has been range-tested.
#ifndef ESPNOW_PHY_RATE_MBPS
#define ESPNOW_PHY_RATE_MBPS 0
#endif
// GPIO toggled around every ESP-NOW hand-off for a logic analyser / scope (-1 = off). Use it together with a marker
// on the STM32 side to measure the stages the chip cannot see by itself (see docs/TIMING_ANALYSIS.md).
#ifndef ESPNOW_MARK_PIN
#define ESPNOW_MARK_PIN -1
#endif

// --- failsafe policy override ---------------------------------------------------------------------------------------
// What the ESP-NOW link does when the STM32 UART goes silent / reports invalid inputs. Normally the STM32 menu decides
// (ENTER_ESPNOW_MODE payload byte 2). This switch pins it on the ESP32 side for testing:
//   -1 = follow the STM32 setting (DEFAULT, unchanged behaviour)
//    0 = STOP: transmit NOTHING, so the drone's own failsafe (ESP-FC receiver timeout) acts
//    1 = SAFE: keep transmitting the safe frame = sticks centred (1500), throttle ESPNOW_SAFE_THROTTLE_US (1000),
//        ch5..ch8 (AUX) all 1000 -> disarmed. See rcmap::safeFrame().
#ifndef ESPNOW_FAILSAFE_POLICY
#define ESPNOW_FAILSAFE_POLICY -1
#endif
#if ESPNOW_FAILSAFE_POLICY < -1 || ESPNOW_FAILSAFE_POLICY > 1
#error "ESPNOW_FAILSAFE_POLICY must be -1 (follow STM32), 0 (STOP) or 1 (SAFE)"
#endif

// --- USB serial diagnostics (5 Hz) ------------------------------------------------------------------------------------
// 1 = print the 8 channel values handed to the radio + link diagnostics (PAIR_REQ heard, PAIR_RES sent, RC_DATA sent)
//     while an ESP-NOW session is active. Written only when the UART TX buffer has room, so it never stalls the
//     real-time path (same rule as the status lines). 0 = off.
#ifndef ESPNOW_DEBUG_CHANNELS
#define ESPNOW_DEBUG_CHANNELS 1
#endif
#ifndef ESPNOW_DEBUG_PERIOD_MS
#define ESPNOW_DEBUG_PERIOD_MS 200      // 5 Hz
#endif
// While still searching for the receiver, print a hint every this many ms if no PAIR_REQ has been heard.
#ifndef ESPNOW_DEBUG_HINT_MS
#define ESPNOW_DEBUG_HINT_MS 5000
#endif

// --- radio transport -----------------------------------------------------------------------------------------------
// 1 = (DEFAULT) the Transmitter talks to the ESP-NOW driver directly (esp_now.h). Independent of the WifiEspNow library
//     and of the Arduino-ESP32 core version (the receive-callback signature changed between core 2.x and 3.x and breaks
//     older WifiEspNow releases: the transmitter then never hears the drone's PAIR_REQ and "searches" forever).
//     Same frames, same pairing logic, same hidden access point as before.
// 0 = the original path through the WifiEspNow library (needs that library, core 2.0.17).
#ifndef ESPNOW_USE_NATIVE
#define ESPNOW_USE_NATIVE 1
#endif
