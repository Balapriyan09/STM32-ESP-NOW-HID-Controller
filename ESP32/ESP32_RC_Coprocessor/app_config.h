// app_config.h - the ONLY place you need to edit for the Arduino IDE build.
// (PlatformIO used -D build flags; the Arduino IDE has no per-sketch flags, so every switch lives here and is
//  shared by all files of the sketch. ESP-NOW tuning knobs are in espnow_config.h.)
#pragma once

#if !defined(ARDUINO_ARCH_ESP32) && !defined(ESP32)
#error "This sketch is for the classic ESP32 (ESP32-WROOM-32). In Tools > Board select 'ESP32 Dev Module' or 'WEMOS LOLIN32'."
#endif

// ---------------------------------------------------------------------------------------------------------------------
// STM32 <-> ESP32 UART link (Serial2). Wiring: ESP32 GPIO16 <- STM32 PB6, ESP32 GPIO17 -> STM32 PB7, GND-GND, 3.3 V.
// ---------------------------------------------------------------------------------------------------------------------
#ifndef STM32_UART_RX_PIN
#define STM32_UART_RX_PIN 16
#endif
#ifndef STM32_UART_TX_PIN
#define STM32_UART_TX_PIN 17
#endif
#ifndef STM32_UART_BAUD
#define STM32_UART_BAUD 921600
#endif

// ---------------------------------------------------------------------------------------------------------------------
// BLE gamepad mode (STM32 menu: "Bluetooth").
//   0 = ESP-NOW only (DEFAULT). Needs only the two ESP-NOW libraries. If the STM32 asks for Bluetooth mode, the
//       ESP32 answers "BLE INIT FAILED" and the STM32 simply stays in RC mode.
//   1 = ESP-NOW + BLE gamepad. Additionally needs the libraries "NimBLE-Arduino" (h2zero) and
//       "ESP32-BLE-Gamepad" (lemmingDev), in versions that match each other.
// ---------------------------------------------------------------------------------------------------------------------
#ifndef ENABLE_BLE_GAMEPAD
#define ENABLE_BLE_GAMEPAD 1
#endif

#ifndef BLE_DEVICE_NAME
#define BLE_DEVICE_NAME "RC Gamepad"
#endif

// ---------------------------------------------------------------------------------------------------------------------
// Transmitter::isConnected(): see espnow_link.cpp. Leave at 0 unless your library header DECLARES
// "bool isConnected() const;" but does not define it (linker error "undefined reference to ...isConnected").
// ---------------------------------------------------------------------------------------------------------------------
#ifndef ESPNOW_DEFINE_ISCONNECTED
#define ESPNOW_DEFINE_ISCONNECTED 0
#endif
