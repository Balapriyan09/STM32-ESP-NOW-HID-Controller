# Host-test execution record

The script `ESP32/ESP32_RC_Coprocessor/test/run_host_tests.sh` was executed during preparation of this repository package.

Observed result: **ALL HOST CHECKS PASSED**.

| Test group | Result |
|---|---|
| Mode manager / failsafe / mapping, default config | 2,752 checks, 0 failures |
| `ESPNOW_STICK_LAYOUT=0` | 2,750 checks, 0 failures |
| `ESPNOW_HYBRID_THROTTLE=0` | 2,750 checks, 0 failures |
| `ESPNOW_FAILSAFE_POLICY=0` (STOP) | 2,747 checks, 0 failures |
| `ESPNOW_FAILSAFE_POLICY=1` (SAFE) | 2,747 checks, 0 failures |
| `ESPNOW_INVERT_MASK=0xF` | 2,752 checks, 0 failures |
| Native ESP-NOW callback stub (Arduino core 2.x signature) | 70 checks, 0 failures |
| Native ESP-NOW callback stub (Arduino core 3.x signature) | 70 checks, 0 failures |
| Legacy WifiEspNow transport stub | 68 checks, 0 failures |
| Intentional reversed-pitch mutation | Detected as expected |
| Firmware logic hand-off timing simulations | Passed for 50 / 100 / 200 Hz normal and stall cases |

The compiler emitted non-fatal warnings from the host stubs / an unused diagnostic parameter. The test runner returned success.

These are host-side tests with stubs. They do **not** validate ESP32 target compilation, STM32 target compilation, actual RF pairing, BLE host interoperability, receiver behavior, or end-to-end latency on physical hardware.
