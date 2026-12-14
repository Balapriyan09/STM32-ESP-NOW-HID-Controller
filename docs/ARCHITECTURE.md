# System architecture

## 1. Board responsibilities

### STM32F411CEU6 transmitter

The STM32 owns the physical controls and all input-side processing:

1. TIM3 TRGO triggers ADC1 scans at a configured 4 kHz.
2. ADC1 writes seven channels into a circular DMA buffer.
3. DMA half/full callbacks wake the input task.
4. The input task validates/copies the active block, averages recent samples and filters/normalizes the controls.
5. The control task applies channel mapping, trims, endpoints and failsafe policy, then publishes the latest control state.
6. The operating-mode task selects the output mode and manages the radio gate / ESP32 session over USART1.

The application uses FreeRTOS task notifications for the ADC → input → control → radio hand-off. The STM32 radio manager owns the nRF24 SPI path in native RC mode.

### ESP32 coprocessor

The ESP32 never samples the joysticks. It receives framed control data from the STM32 over UART2 / `Serial2` and chooses one wireless output implementation:

- `EspNowLink`: RC channel output through ESP-NOW, compatible with the copied `EspNowRcLink` transmitter/protocol implementation.
- `BleGamepadOps`: Bluetooth Low Energy HID gamepad reports using NimBLE and ESP32-BLE-Gamepad.

`ConnectionManager` is the session state machine. It starts only the selected output, verifies its startup/shutdown state, tracks UART freshness and applies the selected failsafe policy.

## 2. Data paths

### ESP-NOW RC session

```text
joystick / buttons / switches
            |
            v
STM32 ADC + GPIO acquisition
            |
            v
filter -> calibration -> channel mapping
            |
            v
RC_CHANNELS (14-byte payload)
            |
            v
BT-UART framing + CRC-8/ATM
            |
            v
USART1 921600 baud / DMA
            |
            v
ESP32 UART2 parser / sequence check
            |
            v
RcState -> rc_mapper (8 channels, 1000..2000 us)
            |
            v
EspNowLink / EspNowRcLink Transmitter
            |
            v
ESP-NOW RC_DATA packet -> paired ESP-FC receiver
```

The ESP-NOW stream rate is selected in the STM32 mode options: 50, 100 or 200 Hz. `OM_ESPNOW_RATE_DEFAULT` is 100 Hz. The 200 Hz option is available as a lower-period mode; measure actual receiver behaviour and radio performance before choosing it for a live vehicle.

### BLE HID gamepad session

```text
joystick / buttons
        |
        v
STM32 input processing + HID input mapping
        |
        v
JOYSTICK_STATE (15-byte payload)
        |
        v
BT-UART framing + CRC-8/ATM
        |
        v
USART1 -> ESP32 Serial2 parser
        |
        v
BleGamepadOps / NimBLE HID service
        |
        v
BLE gamepad reports -> PC / phone / Bluetooth host
```

This is a separate output mode from ESP-NOW. ESP-NOW sends RC channels to an ESP-FC receiver; BLE sends HID gamepad reports to a Bluetooth host.

### Native STM32 RC session

The STM32 can also operate its nRF24L01+ radio directly. In this mode, USART1 is disabled, the ESP32 is idle, and the STM32 radio task sends the nRF24 RC protocol frames to its compatible receiver.

## 3. Mode safety and transition rules

The STM32 operating-mode FSM has a preflight/handshake and radio gate:

- At power-up, the nRF24 path is held while the STM32 checks whether an ESP32 session was left active.
- Before an ESP32 session starts, the ESP32 is probed over UART.
- The nRF24 transmitter is parked before ESP-NOW or BLE mode begins.
- The STM32 waits for the ESP32 `ENTER_*_MODE_ACK` before streaming the selected payload type.
- On exit, the STM32 requests ESP32 shutdown and waits for an acknowledgement / verified idle indication before restoring the nRF24 path.
- A failed or unconfirmed stop does not silently assume the ESP32 radio is off; the safety state keeps the nRF24 path held until confirmation/recovery.

The ESP32 `ConnectionManager` also ensures one output mode at a time. In ESP-NOW mode, BLE is periodically quiesced and kept inactive.

## 4. UART ownership and scheduling

The STM32 `bluetooth_uart.c` module owns USART1 directly:

- PB6 = USART1 TX to ESP32 GPIO16 / UART2 RX.
- PB7 = USART1 RX from ESP32 GPIO17 / UART2 TX.
- 921600 baud, 8-N-1 while enabled.
- DMA2 Stream 7 (channel 4) for normal-mode TX.
- DMA2 Stream 2 (channel 4) for 512-byte circular RX.
- The UART/DMA path is serviced by the Bluetooth task; the module deliberately does not install USART1 or DMA2 interrupt handlers.

Control frames use a priority queue. Joystick/control streaming uses a latest-wins slot so stale queued input frames are not replayed after a UART stall.

## 5. Failsafe behaviour

The STM32 sends the requested ESP-NOW failsafe policy in the `ENTER_ESPNOW_MODE` command:

- `STOP`: stop committing/sending RC frames; the compatible receiver's own link timeout must trigger its failsafe.
- `SAFE`: transmit a safe frame with centered axes, throttle minimum (configured as 1000 us) and AUX channels low (1000 us).

On the ESP32, stale UART input triggers the selected session failsafe; a longer period with no valid UART frames terminates the session and returns the ESP32 to idle. The actual vehicle/receiver failsafe must be bench-tested with motors/propellers disabled before live operation.
