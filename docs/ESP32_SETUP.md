# ESP32 coprocessor setup

## Arduino IDE sketch

Open `ESP32/ESP32_RC_Coprocessor/ESP32_RC_Coprocessor.ino`. The sketch folder name must match the `.ino` basename; keep the other sketch files beside it so Arduino IDE compiles them together.

### Board and libraries

- Board family: classic ESP32 / ESP32-WROOM-32 class module.
- Arduino-ESP32 2.0.17 is the documented baseline and recommended starting point in the included setup notes. A real target build with the installed toolchain has not been verified in this repository review.
- BLE gamepad support is enabled in the current `app_config.h` (`ENABLE_BLE_GAMEPAD=1`). Install compatible versions of `NimBLE-Arduino` (h2zero) and `ESP32-BLE-Gamepad` (lemmingDev).
- ESP-NOW defaults to the native ESP-IDF driver (`ESPNOW_USE_NATIVE=1`), so the default sketch does not require the `WifiEspNow` library. `ESPNOW_USE_NATIVE=0` selects the legacy WifiEspNow path.

Arduino IDE settings documented in the included notes: ESP32 Dev Module (or compatible WEMOS LOLIN32), Core Debug Level None, Upload Speed 460800 and Default partition scheme. Open USB Serial Monitor at 115200 baud for periodic diagnostic output.

## UART wiring

| ESP32 | STM32F411 | Direction |
|---|---|---|
| GPIO16 / UART2 RX | PB6 / USART1_TX | ESP32 receives |
| GPIO17 / UART2 TX | PB7 / USART1_RX | ESP32 transmits |
| GND | GND | Common reference |

Serial link: 921600 baud, 8-N-1. USB serial diagnostics are on the separate primary USB serial interface at 115200 baud.

## Important configuration

| File | Macro | Current default | Purpose |
|---|---|---:|---|
| `app_config.h` | `ENABLE_BLE_GAMEPAD` | `1` | Builds BLE HID gamepad output |
| `app_config.h` | `STM32_UART_RX_PIN` | `16` | UART2 RX pin |
| `app_config.h` | `STM32_UART_TX_PIN` | `17` | UART2 TX pin |
| `app_config.h` | `STM32_UART_BAUD` | `921600` | STM32 ↔ ESP32 UART baud |
| `espnow_config.h` | `ESPNOW_USE_NATIVE` | `1` | Use native ESP-NOW driver |
| `espnow_config.h` | `ESPNOW_STICK_LAYOUT` | `1` | Use current channel layout |
| `espnow_config.h` | `ESPNOW_HYBRID_THROTTLE` | `1` | Combine AUX1 pot with throttle stick |
| `espnow_config.h` | `ESPNOW_PHY_RATE_MBPS` | `0` | Leave ESP-NOW PHY rate at driver default |
| `espnow_config.h` | `ESPNOW_FAILSAFE_POLICY` | `-1` | Follow the STM32-selected failsafe policy |

## ESP-NOW bring-up

The coprocessor uses a pairing/discovery flow compatible with the local `EspNowRcLink` transmitter implementation and the intended ESP-FC receiver. The supplied `README_ARDUINO.md` includes receiver start-up order, pairing counters, stick/channel polarity checks and re-link diagnostics. Follow that guide with motors/propellers disabled.

The USB serial debug output includes pairing request/response counters, RC frame count, packet send errors, received frame diagnostics, CPU hand-off timing and packet gap timing. These values should be collected on the target board; host tests cannot stand in for RF measurements.
