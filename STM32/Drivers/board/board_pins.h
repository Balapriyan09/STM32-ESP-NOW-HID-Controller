#ifndef BOARD_PINS_H
#define BOARD_PINS_H

/*
 * ============================================================
 * STM32F411CEUx RC TRANSMITTER  -  Board Pin Definitions
 *
 * SINGLE SOURCE OF TRUTH for every GPIO used by the application.
 * Do not hard-code ports/pins anywhere else.
 *
 *  Pin   Function              Notes
 *  ----  --------------------  -------------------------------
 *  PA0   ADC1_IN0  (ADC1)      Joystick 1 X
 *  PA1   ADC1_IN1  (ADC2)      Joystick 1 Y
 *  PA2   ADC1_IN2  (ADC3)      Joystick 2 X
 *  PA3   ADC1_IN3  (ADC4)      Joystick 2 Y
 *  PA4   ADC1_IN4  (ADC5)      Potentiometer (AUX1)
 *  PB0   ADC1_IN8  (ADC6)      Auxiliary analog input (POT2)
 *  PB1   ADC1_IN9  (ADC7)      Battery sense (divider)
 *  PA5   SPI1_SCK              nRF24L01+
 *  PA6   SPI1_MISO             nRF24L01+
 *  PA7   SPI1_MOSI             nRF24L01+
 *  PA9   GPIO out              nRF24 CE  (moved from PB0)
 *  PB2   GPIO out              nRF24 CSN (unchanged)
 *  PB10  EXTI10 falling        nRF24 IRQ (unchanged)
 *  PB8   I2C1_SCL              SH1106 OLED
 *  PB9   I2C1_SDA              SH1106 OLED
 *  PA8   TIM1_CH1              Buzzer PWM
 *  PB12..PB15  GPIO OD out     Keypad rows 0..3
 *  PA12, PA15, PB3  GPIO in PU Keypad columns 0..2
 *  PA10  GPIO in PU            Encoder A
 *  PA11  GPIO in PU            Encoder B
 *  PB4   GPIO in PU            Push button 1
 *  PB5   GPIO in PU            Push button 2
 *  PA13/PA14                   SWD (untouched)
 *  PB6/PB7                     USART1 TX/RX (AF7) -> ESP32 GPIO16/GPIO17, configured ONLY in
 *                              Bluetooth HID mode by bluetooth_uart.c (no interrupts; DMA2 S7/S2)
 *  PC14  GPIO in PU            Extra switch SW7 (closed to GND = ON)
 *  PC15  GPIO in PU            Extra switch SW8 (closed to GND = ON)
 *
 * HOW TO CHANGE THE WIRING: edit ONLY the #defines below (port + pin per line), then run
 *   python3 tools/check_pins.py
 * Pin modes (open-drain rows, pulled-up inputs) are set by Board_InitInputs()
 * (Src/board_inputs.c) from these tables. Key numbering / navigation functions:
 * board/board_keymap.h.  Details: docs/PIN_MAPPING_GUIDE.md
 *
 * NOTE: the old SW1..SW4 switch macros (PB12..PB15) were REMOVED:
 * those pins are now exclusively the keypad rows.
 * NOTE: EXTI line 10 is used by PB10 (nRF24 IRQ). PA10 cannot use
 * EXTI at the same time, so the encoder is sampled, not interrupt
 * driven.
 * NOTE: PA15/PB3/PB4 power up as JTAG pins; the firmware reconfigures
 * them as GPIO (SWD-only debugging).
 * ============================================================
 */

/* ---------------- ADC (order == DMA rank order) ---------------- */
#define JOY1_X_GPIO_Port        GPIOA
#define JOY1_X_Pin              GPIO_PIN_0
#define JOY1_Y_GPIO_Port        GPIOA
#define JOY1_Y_Pin              GPIO_PIN_1
#define JOY2_X_GPIO_Port        GPIOA
#define JOY2_X_Pin              GPIO_PIN_2
#define JOY2_Y_GPIO_Port        GPIOA
#define JOY2_Y_Pin              GPIO_PIN_3
#define POT_GPIO_Port           GPIOA
#define POT_Pin                 GPIO_PIN_4
#define AUX_POT2_GPIO_Port      GPIOB
#define AUX_POT2_Pin            GPIO_PIN_0
#define BATT_SENSE_GPIO_Port    GPIOB
#define BATT_SENSE_Pin          GPIO_PIN_1

/* ---------------- nRF24L01+ ---------------- */
#define NRF24_CE_GPIO_Port      GPIOA
#define NRF24_CE_Pin            GPIO_PIN_9
#define NRF24_CSN_GPIO_Port     GPIOB
#define NRF24_CSN_Pin           GPIO_PIN_2
#define NRF24_IRQ_GPIO_Port     GPIOB
#define NRF24_IRQ_Pin           GPIO_PIN_10
#define NRF24_IRQ_EXTI_IRQn     EXTI15_10_IRQn

/* ---------------- OLED I2C ---------------- */
#define OLED_SCL_GPIO_Port      GPIOB
#define OLED_SCL_Pin            GPIO_PIN_8
#define OLED_SDA_GPIO_Port      GPIOB
#define OLED_SDA_Pin            GPIO_PIN_9

/* ---------------- Buzzer ---------------- */
#define BUZZER_GPIO_Port        GPIOA
#define BUZZER_Pin              GPIO_PIN_8

/* ---------------- 4x3 keypad matrix ---------------- */
#define MATRIX_ROWS             4U
#define MATRIX_COLS             3U

/* Every row has its own port, so rows may sit on different ports.
 * Row = open-drain output (driven low while scanned). */
#define MATRIX_ROW0_GPIO_Port   GPIOB
#define MATRIX_ROW0_Pin         GPIO_PIN_12
#define MATRIX_ROW1_GPIO_Port   GPIOB
#define MATRIX_ROW1_Pin         GPIO_PIN_13
#define MATRIX_ROW2_GPIO_Port   GPIOB
#define MATRIX_ROW2_Pin         GPIO_PIN_14
#define MATRIX_ROW3_GPIO_Port   GPIOB
#define MATRIX_ROW3_Pin         GPIO_PIN_15

/* Columns = inputs with pull-up (read low when the key is pressed). */
#define MATRIX_COL0_GPIO_Port   GPIOA
#define MATRIX_COL0_Pin         GPIO_PIN_12
#define MATRIX_COL1_GPIO_Port   GPIOA
#define MATRIX_COL1_Pin         GPIO_PIN_15
#define MATRIX_COL2_GPIO_Port   GPIOB
#define MATRIX_COL2_Pin         GPIO_PIN_3

/* ---------------- Rotary encoder ---------------- */
#define ENC_A_GPIO_Port         GPIOA
#define ENC_A_Pin               GPIO_PIN_10
#define ENC_B_GPIO_Port         GPIOA
#define ENC_B_Pin               GPIO_PIN_11

/* Two extra two-position switches. Wire each between the pin and GND
 * (internal pull-up, closed = ON). PC14/PC15 are the LSE oscillator pins:
 * as plain inputs they work, but they are weak pins - use them only for
 * switches to GND (never as outputs, never driven above 3.3 V) and keep
 * the 32.768 kHz crystal footprint empty. */
#define BOARD_EXTRA_SWITCHES_PRESENT   1
#define SW7_GPIO_Port           GPIOC
#define SW7_Pin                 GPIO_PIN_14
#define SW8_GPIO_Port           GPIOC
#define SW8_Pin                 GPIO_PIN_15

/* ---------------- Independent push buttons ---------------- */
#define BTN1_GPIO_Port          GPIOB
#define BTN1_Pin                GPIO_PIN_4
#define BTN2_GPIO_Port          GPIOB
#define BTN2_Pin                GPIO_PIN_5

/* ---------------- Debug ---------------- */
#define SWDIO_GPIO_Port         GPIOA
#define SWDIO_Pin               GPIO_PIN_13
#define SWCLK_GPIO_Port         GPIOA
#define SWCLK_Pin               GPIO_PIN_14

#endif /* BOARD_PINS_H */
