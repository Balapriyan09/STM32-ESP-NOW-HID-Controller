# Known limitations and validation status

This file records what was present in the uploaded `Transmitter_ESP.zip` and what was verified while preparing this repository.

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

Therefore this snapshot is not independently buildable in a clean STM32CubeIDE workspace as supplied. Restore these files from the working STM32 project or regenerate the project and dependencies from the `.ioc`, then compare the generated configuration against the supplied source before building.

## ESP32 build / hardware status

- The ESP32 sketch and its host-side test stubs are included.
- The included host test suite was executed during this packaging review and passed.
- The real Arduino-ESP32 toolchain build was not run.
- Physical ESP-NOW pairing with the receiver was not tested.
- Physical BLE HID pairing and host compatibility were not tested.
- RF range, packet loss, actual device power use and end-to-end latency were not measured.

## Documentation mismatch corrected

The included earlier `README_ARDUINO.md` contained a stale `ENABLE_BLE_GAMEPAD` default and an older channel-order description. The packaged copy was corrected to match the current source:

- `ENABLE_BLE_GAMEPAD` is `1` in the uploaded `app_config.h`.
- With current `ESPNOW_STICK_LAYOUT=1`, ESP-NOW channel order in `rc_mapper.cpp` is CH0 roll, CH1 pitch, CH2 throttle, CH3 yaw.
- ESP-NOW AUX channels are sourced from the configured L1/L2/R1/R2 switch bits.

Always treat the current code (`app_config.h`, `espnow_config.h`, `rc_mapper.cpp`, `bluetooth_protocol.h`) as the source of truth if a historic note conflicts.

## Host-test execution record

`ESP32/ESP32_RC_Coprocessor/test/run_host_tests.sh` was executed on the packaged source. Result: all host checks passed.

- Mode manager / failsafe / mapping test matrix passed across the six script configurations.
- Native ESP-NOW core-2.x callback stub, native core-3.x callback stub and legacy WifiEspNow stub packet/pairing checks passed.
- The intentional pitch-inversion mutation was detected.
- Event-driven UART-frame-to-radio logic checks passed for nominal rates and simulated stalls.

The host script emits a small number of compiler warnings from the host stubs / unused diagnostic argument; the test process still reports all checks passed.

## Safety

The code paths that control nRF24, ESP-NOW and BLE output should be tested on the bench with motors/propellers disconnected. In particular verify UART loss, ESP32 reset, mode exit, re-entry, receiver failsafe and the switch-bit / throttle channel mapping before any live operation.
