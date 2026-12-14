# Verification: ESP32_RC_Coprocessor vs tx.cpp (uploaded tx_1.cpp, byte-identical to tx.cpp)

Labels: **verified** = executed on a PC here; **model** = computed from stated assumptions; **not verified** = needs hardware or the receiver source.
Run everything: `ORIG_DIR=<original project folder> bash test/run_host_tests.sh` (the ORIG_DIR step compares against the original).

## Compatibility with the receiver (on-air behaviour)
| Check | Result |
|---|---|
| RC_DATA = 14 bytes, ch1-4 int16 LE us, ch5-8 int8 (us-1500)/5, xor checksum init 0x55; decoded by an INDEPENDENT decoder (byte offsets, not the structs) | **verified** |
| Pairing: channel scan 8..13,1.. every 200 ms; PAIR_REQ{ch} -> follow channel, remember MAC, answer PAIR_RES = `FF AA`; invalid channel / bad checksum ignored; foreign MAC ignored while linked; the same drone may re-pair | **verified** (real `Transmitter.cpp`) |
| Silence unless committed: no RC_DATA without `commit()` (the STOP failsafe depends on it) | **verified** |
| Same frames as tx.cpp for the same stick positions: centre, every full deflection, throttle max/min, all 16 AUX combinations | **verified**: byte-identical |
| In between (sweep of 2049 positions per axis) | **verified**: sticks differ by at most 25 us (mean 12 us), throttle by at most 20 us: deadzone shaping only (tx.cpp 5 % rescaled, STM32 80 counts not rescaled) |
| The harness can fail: reversing pitch (`ESPNOW_INVERT_MASK=1`) is caught (4 failures) | **verified** |
| The drone really accepts these frames / library version inside the drone firmware | **not verified** (receiver source unavailable; same `Protocol.h` and README-documented flow) |
| Stick polarity matches tx.cpp | **not verified**: depends on joystick wiring; use the `CH` serial line and `ESPNOW_INVERT_MASK` (README_ARDUINO.md) |

## BLE gamepad mode not disturbed
- 13 files byte-identical to the original (`ble_gamepad.*`, `joystick_mapper.*`, `uart_receiver.*`, `protocol_parser.*`, `rc_mapper.*`, `radio_ops.h`, `failsafe.h`, `app_config.h`): **verified**.
- `connection_manager.cpp` differs by one `#include` and a 3-line override that sits inside the ESP-NOW branch of `handleEnter` and is compiled out by default (`ESPNOW_FAILSAFE_POLICY = -1`); the BLE option byte takes the other branch: **verified** by reading the diff.
- Trace comparison, original vs modified, 5 random seeds x 40 000 steps (~52 000 trace lines each: BLE reports, ESP-NOW frames, link frames, state): **identical** on all seeds. The comparison can fail: forcing the policy changes the ESP-NOW lines and not the BLE lines: **verified**.

## Timing
| Item | Value | Label |
|---|---|---|
| Delay added by the firmware between "UART frame parsed" and "handed to the radio", 50 / 100 / 200 Hz | 0.00 ms mean, 0 ms max (a UART stall of N frames delays at most the stall itself; superseded frames are dropped, never sent late) | **verified** (simulated 1 ms clock; not CPU time) |
| tx.cpp EMA filter (alpha 0.15, 50 Hz): 63 % of a step after / 95 % after | 140 ms / 380 ms | **verified** (computed on the real code) |
| End-to-end ESP32 hand-off, mean (p99) | tx.cpp 123.3 ms (133.1) | **model** |
|  | coprocessor 50 Hz 11.3 ms (21.4), 100 Hz 6.28 ms (11.65), 200 Hz 3.78 ms (6.83) | **model** |
| Air time + receiver | about 0.7 ms at 1 Mbit/s for a ~60 B frame | assumed |
| CPU time per packet and of the debug code on the real ESP32 | printed by the device: `cost_us`, `age_us`, `gap_us` (status line) and `dbg_us` (debug line) | **not verified** until you read them |
Conclusion: at every selectable rate the coprocessor path adds no scheduling delay of its own and is faster than tx.cpp (which is dominated by its EMA filter). 100 Hz is the highest rate the library documents; 200 Hz is outside what I could verify with your receiver.

## What differs from tx.cpp on purpose (not incompatibilities)
Rate (50 Hz fixed vs 50/100/200 from the STM32), no EMA filter, deadzone (STM32 80 counts vs 5 %), AUX = real switch positions instead of latching buttons, polarity set by STM32 reverse / `ESPNOW_INVERT_MASK` instead of `invert=true`, failsafe STOP/SAFE instead of none.

## Changes made in this pass
No change to `Protocol.h`, pairing, channel order, BLE gamepad files or defaults. Added: the `dbg_us` probe, the test suite above, documentation. (The diagnostics and policy switch from the previous pass are described in CHANGES.md.)

## Not done
Compilation with the real Arduino-ESP32 2.0.17 toolchain; any hardware test; reading the drone firmware's library source.


## Pairing fix pass: what is and is not established
Symptom: the STM32 shows "searching" and the transmitter never pairs with the drone, while tx.cpp works with the same firmware.
`firmware_0x00_1.bin` is byte-identical to `firmware_0x00.bin`, and `tx_91d10e.cpp` is identical to `tx.cpp`. The Configurator screenshot
(SPI Rx, channel map AETR1234, bars at 1500 / throttle 1000) shows the receiver mode is right and that no RC data arrives.

**The root cause is NOT confirmed** (no hardware here, and the receiver / library source is not available). Candidates, with what supports each:
1. **Receive path broken by library / core mismatch.** tx.cpp builds with PlatformIO (core 2.x + WifiEspNow); the coprocessor is an Arduino IDE
   sketch whose core is not known. WifiEspNow's receive callback is documented as broken on newer cores (yoursunny/WifiEspNow issue #27). Addressed by the native transport. Supported by the issue report, not by a measurement of your board.
2. **Start-up order / pairing lock.** ESP-FC docs: transmitter first, then the drone; the drone starts a Wi-Fi AP after 30 s without a receiver signal; both sides lock to the first partner until power-cycled. The coprocessor needs menu time to enter ESP-NOW mode and is a different MAC than the tx.cpp board. Not changeable in code: README step-by-step added.
3. **Protocol difference vs the drone's library version** (Protocol.h was never compared with the library source). The counters will show it (`bad=`, `last=`).
4. **Power / brownout** on the STM32 board's ESP32 (Wi-Fi AP + scanning). Visible as resets in the serial log.

Verified here (host, executed): the real `Transmitter` pairs, scans channels and transmits identically over all three radio paths (native with the core 2.x callback, native with the core 3.x callback, WifiEspNow); the driver rules that matter are enforced by the stub (a peer must be registered before `esp_now_send`); counter behaviour; add_peer-failure visibility; the mutation "peer never registered" is caught; BLE gamepad files byte-identical and the 5-seed trace comparison against the original still identical.
Not verified: that the native transport fixes YOUR board (needs one run: read the debug line), anything on real hardware, compilation with the real Arduino-ESP32 toolchain.
