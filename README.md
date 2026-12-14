# STM32-ESP-NOW-HID-Controller

A dual-board wireless controller built using **STM32F411CEU6 + ESP32**. The STM32 reads and processes the physical controls, manages operating modes, and sends framed control data to the ESP32 over USART1. The ESP32 provides two mutually exclusive wireless outputs:

- **ESP-NOW RC link:** converts the control state into eight RC channels and transmits ESP-NOW packets to a compatible ESP-FC receiver.
- **BLE HID gamepad:** sends Bluetooth LE HID gamepad reports to a PC, phone or other Bluetooth host.

The STM32 also retains a separate native nRF24L01+ RC mode.

> **Important:** ESP-NOW mode carries RC-channel packets; it is not HID-over-ESP-NOW. BLE HID is a distinct gamepad output mode.

## Architecture

![STM32 + ESP32 architecture](docs/architecture.svg)

1. STM32F411 samples seven analog inputs with TIM3-triggered ADC1 and circular DMA.
2. FreeRTOS input/control tasks filter and map the axes, switches and buttons.
3. The operating-mode controller selects nRF24 RC, ESP-NOW RC or BLE HID.
4. For ESP32 modes, USART1 carries a framed UART protocol at 921600 baud, 8-N-1.
5. ESP32 `ConnectionManager` starts only the selected output and handles session state, heartbeats and failsafe.

Detailed data flow and safety transitions: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Repository structure

```text
STM32/
  Core/                    STM32 app headers and source
  Drivers/                 CMSIS, STM32 HAL, board, nRF24 and SH1106
  Transmitter_ESP.ioc      CubeMX configuration
ESP32/
  ESP32_RC_Coprocessor/     Arduino sketch, ESP-NOW / BLE output, tests
docs/
  architecture.svg
  pinout.svg
  ARCHITECTURE.md
  PIN_MAPPING.md
  UART_PROTOCOL.md
  ESP32_SETUP.md
  KNOWN_LIMITATIONS.md
  HOST_TEST_RESULTS.md
```

## Main hardware and link

| Part | Role |
|---|---|
| STM32F411CEU6 | Input acquisition, filtering, control mapping and mode FSM |
| ESP32-WROOM-32 class module | ESP-NOW radio coprocessor and BLE HID gamepad |
| nRF24L01+ | Separate STM32 RC mode |
| SH1106 OLED | Menus and status |

STM32 ↔ ESP32 UART wiring:

| STM32F411 | ESP32 | Signal |
|---|---|---|
| PB6 / USART1_TX | GPIO16 / UART2 RX | STM32 → ESP32 |
| PB7 / USART1_RX | GPIO17 / UART2 TX | ESP32 → STM32 |
| GND | GND | Common ground |

Full STM32 wiring table and electrical notes: [docs/PIN_MAPPING.md](docs/PIN_MAPPING.md).

## ESP-NOW channel defaults

Current `ESPNOW_STICK_LAYOUT=1` (`rc_mapper.cpp`):

| Channel | Source |
|---|---|
| CH0 roll | Right-stick X field (`RcState.yaw`) |
| CH1 pitch | Left-stick Y field (`RcState.pitch`) |
| CH2 throttle | Right-stick Y field (`RcState.roll`) blended with AUX1 pot |
| CH3 yaw | Left-stick X field (`RcState.throttle`) |
| CH4–CH7 | L1, L2, R1, R2 switch bits |

Each RC output channel is mapped to 1000–2000 µs. ESP-NOW stream rates are 50 / 100 / 200 Hz; default is 100 Hz. Verify polarity, switch-bit mapping and failsafe on the bench before connecting a live vehicle.

## UART protocol

The STM32 and ESP32 exchange frames with `A5 5A` start bytes, protocol version `01`, message type, sequence, payload length, up to 24 payload bytes and CRC-8/ATM (poly `0x07`, init `0x00`). The ESP-NOW `RC_CHANNELS` payload is 14 bytes; BLE `JOYSTICK_STATE` is 15 bytes.

Full message IDs and payload definitions: [docs/UART_PROTOCOL.md](docs/UART_PROTOCOL.md).

## Setup

### ESP32

Open `ESP32/ESP32_RC_Coprocessor/ESP32_RC_Coprocessor.ino` in Arduino IDE; keep the folder name equal to the `.ino` file basename. The current source has `ENABLE_BLE_GAMEPAD=1`, so install compatible `NimBLE-Arduino` and `ESP32-BLE-Gamepad` libraries. `ESPNOW_USE_NATIVE=1` is the default, so the native ESP-IDF ESP-NOW API is used and `WifiEspNow` is not required. The included setup notes recommend Arduino-ESP32 2.0.17 as the baseline.

See [docs/ESP32_SETUP.md](docs/ESP32_SETUP.md).

### STM32

The upload includes STM32 source and `Transmitter_ESP.ioc`, but it omits STM32CubeIDE project metadata, startup assembly, linker script and FreeRTOS kernel / CMSIS-RTOS middleware sources. Restore or regenerate those build assets before attempting a clean STM32CubeIDE build. Details: [docs/KNOWN_LIMITATIONS.md](docs/KNOWN_LIMITATIONS.md).

## Host verification

The included `ESP32/ESP32_RC_Coprocessor/test/run_host_tests.sh` was executed during package preparation. All host checks passed across the test configurations, including mode/failsafe/channel mapping and ESP-NOW pairing/packet stubs. See [docs/HOST_TEST_RESULTS.md](docs/HOST_TEST_RESULTS.md).

Host tests do **not** verify target builds, real ESP-NOW pairing, BLE host interoperability, RF range, packet loss or end-to-end hardware latency. Collect the ESP32 device timing counters and verify both wireless modes on hardware before making numerical latency claims.

## Safety

Bench-test mode transitions, UART loss, ESP32 reset, receiver timeout, throttle minimum and AUX disarm outputs with motors/propellers disconnected. Never treat host-side tests as proof of failsafe behaviour on a live vehicle.
