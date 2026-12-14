# ESP32 RC coprocessor - Arduino IDE sketch (ESP-NOW + optional BLE HID)

Open `ESP32_RC_Coprocessor/ESP32_RC_Coprocessor.ino`. The sketch folder name must match the `.ino` basename. Keep all companion `.h` / `.cpp` files in the same folder; Arduino IDE compiles them with the sketch.

## 1. One-time setup

1. **Board package:** Arduino-ESP32 by Espressif Systems. The source notes use version **2.0.17** as the recommended baseline. The actual target-toolchain build has not been verified for this uploaded package.
2. **ESP-NOW transport:** `ESPNOW_USE_NATIVE` defaults to `1` in `espnow_config.h`, which uses the native ESP-IDF `esp_now` API. The `WifiEspNow` library is **not required** in the default configuration. Set `ESPNOW_USE_NATIVE` to `0` only to use the legacy WifiEspNow path.
3. **BLE HID libraries:** `ENABLE_BLE_GAMEPAD` is **1 in the current `app_config.h`**, so install compatible versions of `NimBLE-Arduino` (h2zero) and `ESP32-BLE-Gamepad` (lemmingDev). Set `ENABLE_BLE_GAMEPAD` to `0` to produce an ESP-NOW-only build.
4. **Tools menu:** Board = *ESP32 Dev Module* (or *WEMOS LOLIN32*), Core Debug Level = *None*, Upload Speed = 460800, Partition Scheme = *Default*. Upload the sketch.

The local folder contains its own `Transmitter` / `Protocol` / `Common` source, so it does not require the upstream espnow-rclink ZIP to compile those files.

## 2. Wiring

ESP32 GPIO16 (UART2 RX) <- STM32 PB6 (USART1 TX), ESP32 GPIO17 (UART2 TX) -> STM32 PB7 (USART1 RX), GND-GND, 3.3 V logic, 921600 baud, 8-N-1.

USB serial monitor: 115200 baud for status / pairing diagnostics; this is separate from the STM32 UART link.

## 3. Configuration switches

| File | Setting | Current default | Meaning |
|---|---|---:|---|
| `app_config.h` | `ENABLE_BLE_GAMEPAD` | `1` | Also build the BLE HID gamepad mode; needs NimBLE-Arduino + ESP32-BLE-Gamepad |
| `app_config.h` | `ESPNOW_DEFINE_ISCONNECTED` | `0` | Leave at 0 for the local Transmitter implementation |
| `app_config.h` | `STM32_UART_RX_PIN / TX_PIN / BAUD` | `16 / 17 / 921600` | UART to STM32 |
| `espnow_config.h` | `ESPNOW_USE_NATIVE` | `1` | Native ESP-NOW driver; no WifiEspNow dependency |
| `espnow_config.h` | `ESPNOW_PHY_RATE_MBPS` | `0` | Keep driver default PHY rate |
| `espnow_config.h` | `ESPNOW_MARK_PIN` | `-1` | Optional timing marker GPIO |
| `espnow_config.h` | `ESPNOW_FAILSAFE_POLICY` | `-1` | Follow the failsafe policy sent by STM32 |

## 4. Wiring and mode scope

The ESP32 never samples the physical controls. The STM32 sends framed `JOYSTICK_STATE` data for BLE HID mode or `RC_CHANNELS` data for ESP-NOW mode. The ESP32 enables only one wireless output session at a time. ESP-NOW is an RC-channel link to the compatible ESP-FC receiver; BLE HID is a separate Bluetooth gamepad service.

## 5. What changed vs the PlatformIO project
* `main.cpp` -> `.ino`; `platformio.ini` flags/`merge_firmware.py` replaced by `app_config.h` (Arduino has no -D flags).
* BLE code guarded by `ENABLE_BLE_GAMEPAD` (same class name, inert stub when off).
* `Transmitter::isConnected()` definition made weak + switchable; flat folder (no `src/`).
* **Unchanged, byte-identical:** protocol parser, connection manager (mode FSM), RC/joystick mappers, failsafe, UART receiver,
  ESP-NOW link logic, all tunables.

## 6. Verification status (honest)
Done here: your 5 original host test groups pass against these exact files (incl. 200k-step BLE trace-identity and the
real STM32 protocol code); all Arduino-specific files compile warning-free as C++11 and C++17 against stub headers
(ESP32 core 2.0.x builds as gnu++11); an end-to-end run of the real `setup()/loop()` with simulated STM32 frames
(ENTER -> ACK -> 8 correct channels -> 1 packet per frame -> silence on UART loss -> EXIT -> re-enter).
**Not possible here:** a real compile with the ESP32 toolchain/libraries (no network) and anything on hardware.
Run your bench checklist (pairing, T6 failsafe, T9 repeated mode switching) before flying.


## 7. Bring-up checks (ESP-NOW against the ESP-FC receiver)

Open the Serial monitor (115200). While an ESP-NOW session is active a line is printed 5 times per second
(`ESPNOW_DEBUG_CHANNELS` in `espnow_config.h`):

```
CH 1500 1500 1000 1500 1000 1000 1000 1000 | PAIRED ch=7 | pairReq=2 pairRes=2 rc=480(+10) fail=0 alive=0 rx=3 ring=0 | RC_DATA sending | mask=0x0 fsPol=0
```

`CH` is ch0..ch7 = roll, pitch, throttle, yaw, AUX1..4 (= L1, L2, R1, R2), in microseconds, exactly what is handed to the radio
(AUX values on the air are quantised to 5 us).

### 1. Stick polarity
ESP-FC's Receiver tab expects the usual polarity. Move each stick and read the `CH` line:

Current `ESPNOW_STICK_LAYOUT=1` source mapping (`rc_mapper.cpp`):

| ESP-NOW channel | STM32 state source | Notes |
|---|---|---|
| ch0 roll | `RcState.yaw` (right-stick X field) | `ESPNOW_REV_ROLL` applies the configured sign |
| ch1 pitch | `RcState.pitch` (left-stick Y field) | `ESPNOW_REV_PITCH` applies the configured sign |
| ch2 throttle | `RcState.roll` (right-stick Y field) + AUX1 pot | Hybrid throttle is enabled by default; stick gain is 50% |
| ch3 yaw | `RcState.throttle` (left-stick X field) | `ESPNOW_REV_YAW` applies the configured sign |
| ch4..ch7 | L1, L2, R1, R2 switch bits | each outputs 1000 / 2000 us |

The code's default reverse flags are set in `espnow_config.h`. Verify actual directions on the bench and use the serial `CH` line before connecting a vehicle. The optional `ESPNOW_INVERT_MASK` bit positions are:

| bit | value | channel |
|---|---|---|
| 0 | 0x1 | roll |
| 1 | 0x2 | pitch |
| 2 | 0x4 | throttle |
| 3 | 0x8 | yaw |

Example, pitch and yaw reversed: `#define ESPNOW_INVERT_MASK 0x9u`. (Reversing in the STM32 menu changes every mode, not only ESP-NOW.)
AUX1..4 = L1, L2, R1, R2 (switch bits set in `espnow_config.h`, STM32 must send them); put your arm function on whichever of these you assign in the FC. Power up with the arm switch DOWN.

### 2. Failsafe policy
`ESPNOW_FAILSAFE_POLICY` in `espnow_config.h`: `-1` follow the STM32 menu (default), `0` STOP (send nothing, the drone's
own failsafe acts), `1` SAFE (keep sending sticks 1500, throttle 1000, AUX 1000). Switching the transmitter off always
produces silence on air, which triggers the drone's receiver failsafe regardless of this setting.

### 3. Re-linking after a session restart
The receiver may stay locked to the previous pairing. Read the counters:

| What you see | Meaning |
|---|---|
| `SEARCH`, `pairReq=0` for 5 s (a hint line is printed) | the drone is not beaconing: power-cycle the drone (transmitter on first), check Receiver mode = SPI Rx |
| `PAIRED`, `pairReq` keeps rising every ~50 ms | the drone keeps asking: it does not receive our PAIR_RES (channel / interface mismatch) |
| `PAIRED`, `rc=` rising (`+10` per 200 ms at 50 Hz) | RC_DATA is handed to the radio; confirm in the Configurator Receiver tab |
| `PAIRED`, `+0` and not FAILSAFE | no frames arrive from the STM32 over the UART |
| `fail` rising | `esp_now_send()` / native transport send returned an error |
| `alive` rising | the receiver sends FC_ALIVE (the protocol defines it, but `alive=0` alone proves nothing) |

No automatic reconnect without pairing is implemented.


## 8. Pairing: "searching" and never connects

### Start-up order (from the ESP-FC wireless documentation)
1. Put the STM32 into ESP-NOW mode and wait until it shows **searching**.
2. THEN power up the drone / flight controller. ESP-FC starts its own "ESP-FC" Wi-Fi access point when it sees no receiver signal for
   30 s after power-up, and while that access point is active the drone cannot be armed and must be rebooted.
3. The receiver stays paired to the FIRST transmitter it paired with until it is power-cycled, and the transmitter ignores other
   receivers the same way (espnow-rclink README). The coprocessor is a different ESP32 (different MAC) from the tx.cpp board:
   after flying with tx.cpp, **power-cycle the drone** before trying the coprocessor, and after every ESP-NOW restart on the STM32.

### Reading the debug line while searching
`raw` = every ESP-NOW frame the radio delivered (any device, valid or not); `bad=len/sum` = dropped as too short/long / wrong checksum;
`last=type/len` = the most recent frame heard; `apFail` / `err` = failed peer registration / send (`err` is the ESP-IDF `esp_now_*` code).
After `ESPNOW_DEBUG_HINT_MS` the sketch prints a hint chosen from these counters.

| Reading | Meaning | What to do |
|---|---|---|
| `raw=0` for many seconds, drone on | the radio hears no ESP-NOW frame at all | drone not beaconing (already paired / in its Wi-Fi AP mode: power-cycle it after step 1) or this ESP32 cannot receive: look for resets / brownouts, antenna, supply; keep `ESPNOW_USE_NATIVE 1` |
| `raw>0`, `bad` about equal to `raw` | frames arrive but fail length / checksum | protocol mismatch with the drone firmware: send me the `last=` values |
| `raw>0` valid, `pairReq=0` | the drone talks but sends no PAIR_REQ | it is already linked to another transmitter or not in receiver-discovery mode: power-cycle the drone |
| `pairReq>0`, `apFail>0` or `err!=0` | peer registration / reply failed | send me the `err` value |
| `pairReq>0`, `PAIRED`, `rc` rising, Configurator bars still 1500 / 1000 | link is up | check Receiver mode = SPI Rx, channel map AETR1234, and that the drone was not already locked to another transmitter |
