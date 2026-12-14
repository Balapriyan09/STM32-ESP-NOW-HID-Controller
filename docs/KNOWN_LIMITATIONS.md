# Known limitations and validation status

## STM32 package omissions

The uploaded STM32 source snapshot contains:

- `Core/Inc` and `Core/Src` application files.
- `Drivers/CMSIS` headers and STM32F4 HAL headers/sources.
- `Drivers/board`, nRF24 and SH1106 driver folders.
- `Transmitter_ESP.ioc`.

The upload does **not** contain the following STM32CubeIDE build assets:

- `.project`, `.cproject` or `.mxproject` workspace/project metadata.
- STM32F411 startup assembly file.
- STM32F411 flash/RAM linker script.
- FreeRTOS kernel source and CMSIS-RTOS v2 adapter sources (only `FreeRTOSConfig.h` and application integration files are present).

Therefore this snapshot is not independently buildable in a clean STM32CubeIDE workspace as supplied. Restore these files from the working STM32CubeIDE project or regenerate the project and dependencies from the `.ioc`, then compare the generated configuration against the supplied source before building.

## ESP32 build / hardware status

- The ESP32 sketch and its host-side test stubs are included.
- The included host test suite was executed during this packaging review and passed.
- The real Arduino-ESP32 toolchain build was not run.
- Physical ESP-NOW pairing with the receiver was not tested.
- Physical BLE HID pairing and host compatibility were not tested.
- RF range, packet loss, actual device power use and end-to-end latency were not measured.

## Documentation mismatch corrected

The earlier `README_ARDUINO.md` in the upload contained a stale `ENABLE_BLE_GAMEPAD` default and an older channel-order description. The packaged copy was corrected to match the current source:

- `ENABLE_BLE_GAMEPAD` is `1` in the uploaded `app_config.h`.
- With current `ESPNOW_STICK_LAYOUT=1`, ESP-NOW channel order in `rc_mapper.cpp` is CH0 roll, CH1 pitch, CH2 throttle, CH3 yaw.
- ESP-NOW AUX channels are sourced from the configured L1/L2/R1/R2 switch bits.

Treat the current code (`app_config.h`, `espnow_config.h`, `rc_mapper.cpp`, `bluetooth_protocol.h`) as the source of truth if a historic note conflicts.

## Host-test execution record

The included `ESP32/ESP32_RC_Coprocessor/test/run_host_tests.sh` was executed on the prepared source. All host checks passed across the test configurations, including mode/failsafe/channel mapping, native ESP-NOW callback stubs, legacy transport stubs, a mutation test and simulated frame hand-off timing.

The host script emits a small number of compiler warnings from the host stubs / an unused diagnostic argument; the test process still reports all checks passed.

These are host-side tests with stubs. They do **not** validate ESP32 target compilation, STM32 target compilation, actual RF pairing, BLE host interoperability, receiver behaviour or end-to-end latency on hardware.

## Safety

Test the code paths that control nRF24, ESP-NOW and BLE on the bench with motors/propellers disconnected. Verify UART loss, ESP32 reset, mode exit/re-entry, receiver failsafe and switch-bit / throttle mapping before live operation.
