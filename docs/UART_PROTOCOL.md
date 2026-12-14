# STM32 ↔ ESP32 UART protocol

The protocol is defined in `STM32/Core/Inc/bluetooth_protocol.h` and implemented by `STM32/Core/Src/bluetooth_protocol.c`. The ESP32 counterpart is `ESP32/ESP32_RC_Coprocessor/protocol_parser.h/.cpp`.

## Frame format

| Offset | Size | Field | Value / meaning |
|---:|---:|---|---|
| 0 | 1 | SOF1 | `0xA5` |
| 1 | 1 | SOF2 | `0x5A` |
| 2 | 1 | Version | `0x01` |
| 3 | 1 | Message type | Message ID |
| 4 | 1 | Sequence | 8-bit message sequence |
| 5 | 1 | Length | Payload bytes, 0–24 |
| 6… | 0–24 | Payload | Message-specific data |
| final | 1 | CRC-8/ATM | Covers all preceding frame bytes |

CRC-8/ATM uses polynomial `0x07`, initial value `0x00`, no reflection. The parser checks start markers, payload length, version, sequence freshness and CRC, and resynchronizes by advancing through invalid input.

## Message IDs used by this firmware

| Message | ID | Direction | Purpose |
|---|---:|---|---|
| `HELLO` | `0x01` | either | Session / firmware state probe |
| `HELLO_ACK` | `0x02` | either | Probe response |
| `ENTER_BLE_MODE` | `0x10` | STM32 → ESP32 | Request BLE HID session |
| `ENTER_BLE_MODE_ACK` | `0x11` | ESP32 → STM32 | BLE start result |
| `EXIT_BLE_MODE` | `0x12` | STM32 → ESP32 | Stop active ESP32 output session |
| `EXIT_BLE_MODE_ACK` | `0x13` | ESP32 → STM32 | Stop result |
| `ENTER_ESPNOW_MODE` | `0x14` | STM32 → ESP32 | Request ESP-NOW RC session |
| `ENTER_ESPNOW_MODE_ACK` | `0x15` | ESP32 → STM32 | ESP-NOW start result |
| `JOYSTICK_STATE` | `0x20` | STM32 → ESP32 | BLE HID axes/buttons state |
| `RELEASE_ALL_BUTTONS` | `0x21` | STM32 → ESP32 | Clear HID state |
| `RC_CHANNELS` | `0x22` | STM32 → ESP32 | ESP-NOW RC state |
| `HEARTBEAT` | `0x30` | either | Session status / diagnostics |
| `ERROR` | `0x3F` | either | Error result and detail |

## ESP-NOW mode command

`ENTER_ESPNOW_MODE` carries three bytes:

1. Requested stream frequency: 50, 100 or 200 Hz.
2. AUX mapping selection.
3. Failsafe policy: `0` = STOP, `1` = SAFE.

The ESP32 replies with a two-byte payload: acknowledged sequence number and result code.

## RC_CHANNELS payload (14 bytes)

| Byte offset | Size | Field |
|---:|---:|---|
| 0–1 | 2 | Roll, signed 16-bit little-endian |
| 2–3 | 2 | Pitch, signed 16-bit little-endian |
| 4–5 | 2 | Throttle, signed 16-bit little-endian |
| 6–7 | 2 | Yaw, signed 16-bit little-endian |
| 8–9 | 2 | AUX1 |
| 10–11 | 2 | AUX2 |
| 12 | 1 | Switch bitmap (SW1–SW8 bits) |
| 13 | 1 | Status flags |

The ESP32 converts the state into eight RC channel values (1000–2000 us) and passes them to its ESP-NOW transmitter. Current source defaults map CH0=roll, CH1=pitch, CH2=throttle (with AUX1 hybrid blend) and CH3=yaw. CH4–CH7 are mapped to L1/L2/R1/R2 switch bits by `espnow_config.h`.

## JOYSTICK_STATE payload (15 bytes)

The BLE gamepad mode transports six signed 16-bit axes (little-endian), a 16-bit button bitmap, and one flags byte. The ESP32 turns that payload into BLE HID gamepad reports.
