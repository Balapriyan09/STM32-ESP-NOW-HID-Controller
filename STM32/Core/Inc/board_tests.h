/*
 * board_tests.h - stand-alone peripheral bring-up tests (no RTOS).
 *
 * Build with  -DAPP_TEST_MODE  (optionally -DBOARD_TEST_ID=n).
 * main() then calls BoardTest_Run() instead of starting the scheduler.
 * Results are shown on the OLED and mirrored in g_board_test so they can
 * be watched as live expressions in the debugger.
 *
 *  BOARD_TEST_ID  0 = cycle through all tests (PB4 = next test)
 *                 1 = ADC (7 channels)       5 = push buttons PB4 / PB5
 *                 2 = nRF24 (CE, SPI, TX)    6 = SH1106 display patterns
 *                 3 = keypad matrix          7 = buzzer PWM sweep
 *                 4 = rotary encoder
 */
#ifndef BOARD_TESTS_H
#define BOARD_TESTS_H

#include <stdint.h>

#ifndef BOARD_TEST_ID
#define BOARD_TEST_ID 0
#endif

typedef struct
{
    uint8_t  test_id;
    uint16_t adc[7];
    uint32_t adc_irqs;
    uint8_t  nrf_init_ok, nrf_ce_ok, nrf_probe;
    uint32_t nrf_tx_ok, nrf_tx_fail;
    uint8_t  nrf_irq_level;
    uint16_t keys;
    int32_t  enc_count;
    uint8_t  buttons;
    uint8_t  oled_ok;
} BoardTestState;

extern volatile BoardTestState g_board_test;

void BoardTest_Run(void);      /* never returns */

#endif
