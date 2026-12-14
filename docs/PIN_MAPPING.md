# STM32F411CEU6 pin mapping

![STM32 pinout](pinout.svg)

The mapping below is transcribed from `STM32/Drivers/board/board_pins.h`, `STM32/Core/Src/main.c` and `STM32/Transmitter_ESP.ioc`.

## ADC inputs

| STM32 pin | ADC channel | Function |
|---|---|---|
| PA0 | ADC1_IN0 | Joystick 1 X |
| PA1 | ADC1_IN1 | Joystick 1 Y |
| PA2 | ADC1_IN2 | Joystick 2 X |
| PA3 | ADC1_IN3 | Joystick 2 Y |
| PA4 | ADC1_IN4 | AUX1 potentiometer |
| PB0 | ADC1_IN8 | AUX2 potentiometer |
| PB1 | ADC1_IN9 | Battery voltage sense through divider |

ADC sequence order is PA0, PA1, PA2, PA3, PA4, PB1, PB0 in `Transmitter_ESP.ioc` (ADC channels 0, 1, 2, 3, 4, 9, 8). Do not assume the DMA rank order is the numerical order of ADC channel IDs.

## Wireless interfaces

| STM32 pin | Peripheral / mode | Destination |
|---|---|---|
| PA5 | SPI1_SCK | nRF24L01+ SCK |
| PA6 | SPI1_MISO | nRF24L01+ MISO |
| PA7 | SPI1_MOSI | nRF24L01+ MOSI |
| PA9 | GPIO output | nRF24L01+ CE |
| PB2 | GPIO output | nRF24L01+ CSN |
| PB10 | EXTI10 falling edge | nRF24L01+ IRQ |
| PB6 | USART1_TX | ESP32 GPIO16 / UART2 RX |
| PB7 | USART1_RX | ESP32 GPIO17 / UART2 TX |

The custom UART module configures USART1 at 921600 baud, 8-N-1 when the ESP32 session is enabled. It disables/deinitializes the peripheral after the session. USART1 is not a continuously active radio path in native nRF24 RC mode.

## Display and buzzer

| STM32 pin | Peripheral | Destination |
|---|---|---|
| PB8 | I2C1_SCL | SH1106 OLED SCL |
| PB9 | I2C1_SDA | SH1106 OLED SDA |
| PA8 | TIM1_CH1 PWM | Buzzer |

I2C1 is configured for 400 kHz in the `.ioc`.

## User interface

| STM32 pin(s) | Function |
|---|---|
| PB12, PB13, PB14, PB15 | 4 keypad rows, open-drain outputs |
| PA12, PA15, PB3 | 3 keypad columns, inputs with pull-ups |
| PA10, PA11 | Rotary encoder A/B (polled) |
| PB4, PB5 | Independent push buttons |
| PC14, PC15 | Extra switches SW7/SW8, to GND when ON |
| PA13, PA14 | SWDIO / SWCLK debug interface |

## Wiring / electrical notes

- STM32 and ESP32 grounds must be connected.
- UART signals are 3.3 V logic. Do not connect 5 V UART outputs directly to STM32/ESP32 pins.
- Confirm the ESP32 module's current and supply requirements; do not assume the STM32 board's 3.3 V regulator has enough margin for Wi-Fi transmit peaks.
- PC14 and PC15 are LSE oscillator pins. They are used as pulled-up switch inputs here; leave the 32.768 kHz crystal footprint unpopulated when using them as switches. Avoid using these pins as outputs.
- PA15, PB3 and PB4 are JTAG-capable pins repurposed as GPIO. The firmware uses SWD on PA13/PA14.
- Confirm the physical battery divider values and ensure the ADC input remains within the STM32 voltage limits.
- The nRF24L01+ connection is the separate native RC mode; ESP-NOW and BLE sessions use the ESP32 on UART1.
