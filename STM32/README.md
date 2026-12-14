# STM32F411 transmitter firmware snapshot

This directory contains the STM32-side control firmware source and the CubeMX configuration file:

- `Core/Inc` and `Core/Src` — input acquisition, filtering, channel mapping, operating-mode FSM, UART bridge, nRF24 radio, UI and FreeRTOS application code.
- `Drivers/` — board definitions, STM32 CMSIS/HAL sources and nRF24 / SH1106 drivers.
- `Transmitter_ESP.ioc` — STM32CubeMX configuration for STM32F411CEU6.

**Build completeness:** the supplied ZIP did not include `.project` / `.cproject`, the STM32F411 startup assembly, linker script, or FreeRTOS kernel/CMSIS-RTOS middleware sources. Restore these from the working STM32CubeIDE project or regenerate the project from the `.ioc` and add the matching middleware before attempting a clean target build. See `../docs/KNOWN_LIMITATIONS.md`.
