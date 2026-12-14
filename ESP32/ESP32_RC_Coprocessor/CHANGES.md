# Changes (ESP32_RC_Coprocessor, ESP-NOW compatibility pass against tx.cpp)

Unchanged on purpose: `Protocol.h`, the pairing logic, the channel order (ch0 pitch, ch1 roll, ch2 throttle, ch3 yaw,
ch4-7 AUX, 1000-2000 us), `ESPNOW_PHY_RATE_MBPS = 0`, `ESPNOW_DEFINE_ISCONNECTED = 0`.

| File | Change | Why |
|---|---|---|
| `Transmitter.h`, `Transmitter.cpp` | Kept the lock-free ring buffer (no `std::queue` anywhere). Added read-only counters (`Stats`) and accessors `state()`, `channel()`, `peer()`; `_send()` now returns the `WifiEspNow.send()` result | task 4: show PAIR_REQ heard / PAIR_RES sent / RC_DATA sent / send failures. Counting only, behaviour identical |
| `espnow_config.h` | New `ESPNOW_FAILSAFE_POLICY` (-1 follow STM32, 0 STOP, 1 SAFE) and `ESPNOW_DEBUG_*` switches | tasks 2, 3 |
| `connection_manager.cpp` | Applies `ESPNOW_FAILSAFE_POLICY` when an ESP-NOW session is entered | task 3 |
| `espnow_link.h`, `espnow_link.cpp` | `lastCh[8]` (last channels handed to the radio) and `diag()` snapshot of the Transmitter counters | tasks 2, 4 |
| `ESP32_RC_Coprocessor.ino` | 5 Hz `CH ...` debug line, PAIR_REQ event line (max 2/s), "no PAIR_REQ heard" hint after 5 s searching. Written only if the UART TX buffer has room | tasks 2, 4 |
| `ESP32_RC_Coprocessor.ino` (2nd pass) | The debug line also prints `dbg_us`, the worst CPU time of one `espnowDebug()` call since the previous line | measured on the device, so the cost of the added diagnostics is visible instead of assumed |
| `test/verify_vs_txcpp.cpp`, `test/txcpp_math.h`, `test/host_stubs/` | NEW: real `Transmitter` + real `rc_mapper` vs tx.cpp's own shaping code (extracted verbatim), independent frame decoder, pairing flow | compatibility with the receiver's protocol and with tx.cpp |
| `test/trace_regression.cpp`, `test/logic_latency_final.cpp`, `test/run_host_tests.sh` | NEW: original-vs-modified trace comparison (BLE gamepad + ESP-NOW), logic latency, one-command runner | proves BLE gamepad mode is undisturbed; latency |
| `test/test_manager.cpp` | New tests: policy override, safe frame (1500/1000/AUX 1000), mapping direction vs `ESPNOW_INVERT_MASK`; the stop test now allows the one final safe frame of the SAFE policy | tasks 2, 3 |
| `README_ARDUINO.md` | Bring-up checks: polarity, failsafe, re-link diagnostics | all |

Task 1: the project in `ESP32_RC_Coprocessor.zip` already uses the ring-buffer `Transmitter`. The copy nested in
`ESP32_RC_Coprocessor_1.zip` still uses `std::queue` (heap allocation in the Wi-Fi task) and has the wrong bounds check
(`c < MIN && c > MAX`); do not use it.

Checked: host tests 2730 checks, 0 failures, in the default build and with `ESPNOW_FAILSAFE_POLICY` 0 and 1 and
`ESPNOW_INVERT_MASK=0xF`; `Transmitter.cpp`, `espnow_link.cpp` and the sketch pass a syntax check against stub headers.
NOT done: compilation with the real Arduino-ESP32 2.0.17 toolchain, and any test on hardware.


## Pairing fix pass ("searching" and never connects)
| File | Change | Why |
|---|---|---|
| `espnow_config.h` | `ESPNOW_USE_NATIVE` (default 1) | one switch between the direct ESP-NOW driver and the WifiEspNow library |
| `Transmitter.h`, `Transmitter.cpp` | Native transport: `esp_now_init`, receive hook for core 2.x AND 3.x signatures, peer registered on the soft-AP interface before PAIR_RES, `end()`/destructor; extra counters `rxRaw`, `rxBadLen`, `rxBadSum`, `addPeerFail`, `lastRxType/Len`, `lastEspError()`. Pairing logic, frames and channel scan unchanged | WifiEspNow's receive callback is incompatible with newer cores (IDF 5): the transmitter would never hear the drone's PAIR_REQ |
| `Common.h` | Does not include the WifiEspNow library in native mode | one dependency less |
| `espnow_link.h`, `espnow_link.cpp` | Teardown through `Transmitter::end()`; richer `diag()` | consistent for both transports |
| `ESP32_RC_Coprocessor.ino` | Debug line shows `raw`, `bad`, `last`, `apFail`, `err`; hint text chosen from the counters; UART TX buffer 1024 | shows exactly where pairing stops |
| `test/host_stubs/*`, `test/verify_vs_txcpp.cpp`, `test/run_host_tests.sh` | Harness runs the real `Transmitter` over three radio paths (native/core 2.x, native/core 3.x, WifiEspNow); driver rules mimicked (peer must exist before send); new counter and add_peer-failure tests | verification |
| `README_ARDUINO.md` | Start-up order, counter table | usage |

## AUX buttons pass (PC14, PC15, BT ID 11, PB5)
| File | Change | Why |
|---|---|---|
| `joystick_mapper.cpp` | PC14, PC15 (source bits 12, 13) -> new HID buttons 13, 14. BT ID 11 (bit 14) -> L1, PB5 (bit 15) -> R1, ORed with the existing L1/R1 sources. Bit positions are constants at the top of the file | requested assignment |
| `ble_gamepad.cpp` | Button count 12 -> 14, report mask 0x3FFF, loop 14 | expose the two new buttons |

The STM32 must set bits 12..15 of the JOYSTICK_STATE button bitmap.

## Stick layout, hybrid throttle, AUX bits (ESP-NOW / RC mode)
The previous stick change was made in the BLE gamepad mapper, which the ESP-NOW link does not use; it has been reverted
(BLE axes are as in the original upload; the BLE button additions stay).

| File | Change | Why |
|---|---|---|
| `rc_mapper.cpp` | `ESPNOW_STICK_LAYOUT 1`: left Y = throttle (ch2), left X = yaw (ch3), right X = roll (ch1), right Y = pitch (ch0). Throttle = AUX1 pot + left-Y stick * 50 % (hybrid), clamped | requested layout |
| `rc_mapper.cpp` | AUX channels ch4..ch7 read the switch bits named by `ESPNOW_AUX_BIT_CH4..7` | assign PC14, PC15, BT 11, PB5 |
| `espnow_config.h` | New `ESPNOW_STICK_LAYOUT`, `ESPNOW_HYBRID_THROTTLE`, `ESPNOW_THROTTLE_STICK_GAIN_PCT`, `ESPNOW_AUX_BIT_CH4..7` | all tunables in one place; layout 0 restores the old behaviour |
| `test/*` | New-layout mapping test; legacy layout kept for the tx.cpp comparison | verification |

## Rev. 3: throttle/roll swap, roll/pitch swap, reversed axes, yaw reversed (ESP-NOW)
| File | Change |
|---|---|
| `rc_mapper.cpp`, `espnow_config.h` | ch0 pitch <- RcState.pitch, ch1 roll <- RcState.roll, ch2 throttle <- RcState.yaw (+ AUX1 pot), ch3 yaw <- RcState.throttle; each reversed via `ESPNOW_REV_PITCH/ROLL/THROTTLE_STICK/YAW` (all 1; throttle: stick part only) |
| `espnow_config.h` | AUX comments: ch4 PC14, ch5 PC15, ch6 L1 (BT 11), ch7 R1 (PB5). The ESP32 only sees `RcState.switches`, so the STM32 must set those bits |
| `test/test_manager.cpp` | expectations computed from the config macros |

## Rev. 4: channel slots moved, L1/L2/R1/R2 on AUX (ESP-NOW only, BLE gamepad untouched)
| File | Change |
|---|---|
| `rc_mapper.cpp` | Layout 1 output order: ch0 = throttle (was ch2), ch1 = pitch (was ch0), ch2 = roll (was ch1), ch3 = yaw. `safeFrame()` puts the 1000 us safe throttle on ch0 (layout 1) |
| `espnow_config.h` | AUX ch4..ch7 = L1, L2, R1, R2 via new `ESPNOW_SWBIT_L1/L2/R1/R2` (default switch bits 0..3). The STM32 must set those bits in `RcState.switches` |
| `test/test_manager.cpp` | Expectations updated: new slot order, safe frame, each button alone drives only its AUX |
| `joystick_mapper.*`, `ble_gamepad.*` | NOT modified |

## Rev. 5: hybrid pot back on the throttle channel, button diagnostics
| File | Change |
|---|---|
| `rc_mapper.cpp` | Order now ch0 roll (right X), ch1 pitch (left Y), ch2 throttle (right Y + AUX1 pot hybrid), ch3 yaw. Safe frame throttle back on ch2. The receiver is AETR, so rev. 4's ch0 was ROLL and carried the pot |
| `rc_mapper.cpp`, `espnow_config.h` | `ESPNOW_BUTTONS_ON_ALL_AUX_MAPS` (default 1): L1/L2/R1/R2 on ch4..ch7 whatever AUX map the STM32 menu sent (before, only map 0 used them) |
| `ESP32_RC_Coprocessor.ino`, `connection_manager.h` | Serial line prints `sw=0xNN auxmap=N` (raw switches byte) to find the real bit of each button |
