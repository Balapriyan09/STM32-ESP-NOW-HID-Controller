/*
 * board_inputs.h - GPIO configuration + pin table of all keypad / encoder / button inputs,
 * generated from board/board_pins.h (single source of truth).
 */
#ifndef BOARD_INPUTS_H
#define BOARD_INPUTS_H

#include <stdint.h>
#include <stdbool.h>
#include "stm32f4xx_hal.h"

typedef enum
{
    BPIN_ROW = 0,      /* keypad row: open-drain output, idle high (Hi-Z) */
    BPIN_COL,          /* keypad column: input, pull-up                    */
    BPIN_ENC_A,
    BPIN_ENC_B,
    BPIN_BUTTON,       /* PB4 / PB5 style push button                      */
    BPIN_SWITCH        /* SW7 / SW8 style switch to GND                    */
} BoardPinRole;

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t      pin;        /* GPIO_PIN_x mask */
    uint8_t       role;       /* BoardPinRole    */
    uint8_t       index;      /* row / column / button number */
} BoardPin;

/* All input pins, rows first, then columns, encoder, buttons, switches. */
extern const BoardPin g_board_inputs[];
extern const uint8_t  g_board_input_count;

/* Configure every pin of the table (clocks, modes, pulls, idle levels). */
void Board_InitInputs(void);

/* "PB12" style name (out must hold 5 bytes). */
void Board_PinName(const GPIO_TypeDef *port, uint16_t pin, char out[5]);

#endif
