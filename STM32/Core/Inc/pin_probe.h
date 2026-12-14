/*
 * pin_probe.h - keypad wiring finder ("LEARN mode") for keypads whose wires are mixed up.
 *
 * Build with  -DAPP_PIN_PROBE  (CubeIDE: Project > Properties > C/C++ Build > Settings >
 * MCU GCC Compiler > Preprocessor). The firmware then treats the 7 keypad pins
 * (4 rows + 3 columns of board_pins.h) as a neutral set of lines: it drives one low at a time
 * and sees which other line goes low. A pressed key connects exactly two lines.
 *
 * LEARN: press the keys in the order of the keypad layout - K1 (top-left), K2, K3, then the
 * second row K4..K6, K7..K9, K10..K12 - one at a time, releasing each. After the 12th key
 * g_pin_probe.solved == 1 and rows_text / cols_text hold the pins to write into board_pins.h
 * as MATRIX_ROW0..3 and MATRIX_COL0..2 (in that order). Write 0 to learn_key to start again.
 *
 * Without learning, last_text always shows the line pair of the key currently pressed.
 */
#ifndef PIN_PROBE_H
#define PIN_PROBE_H

#include <stdint.h>
#include <stdbool.h>

#define PROBE_MAX_PINS   8U
#define PROBE_KEYS       12U
#define PROBE_NO_PIN     0xFFU

typedef enum
{
    PROBE_ERR_NONE = 0,
    PROBE_ERR_DUPLICATE_PAIR,   /* this key shorts the same two lines as an earlier key          */
    PROBE_ERR_MULTIPLE_KEYS,    /* more than one key down: release all, press the next key alone  */
    PROBE_ERR_NOT_A_MATRIX      /* the 12 pairs do not form a 4 x 3 matrix (wrong order / wiring) */
} PinProbeError;

typedef struct
{
    uint8_t  n;                          /* lines under test (rows + columns = 7)                */
    char     name[PROBE_MAX_PINS][5];    /* "PB12"                                               */
    uint8_t  cur[PROBE_MAX_PINS];        /* while line i was low: bit j = line j reads low        */
    uint32_t cycles;                     /* completed scan cycles (must count)                    */

    /* live: the key that is pressed right now */
    uint8_t  last_a, last_b;             /* line indices, PROBE_NO_PIN = nothing pressed          */
    char     last_text[12];              /* "PB13-PA15" or "-"                                    */

    /* learn */
    uint8_t  learn_key;                  /* next key to press: 0 = K1 ... 12 = finished           */
    uint8_t  pair_a[PROBE_KEYS], pair_b[PROBE_KEYS];
    uint8_t  error;                      /* PinProbeError                                         */
    uint8_t  solved;                     /* 1 = rows / columns derived                            */
    uint8_t  row_line[4], col_line[3];   /* line indices                                          */
    char     rows_text[24];              /* "PB12 PB13 PB14 PB15"  -> MATRIX_ROW0..3              */
    char     cols_text[20];              /* "PA12 PA15 PB3"        -> MATRIX_COL0..2              */

    /* internal */
    uint8_t  cand_a, cand_b, stable;
    bool     armed;
} PinProbe;

extern PinProbe g_pin_probe;

/* Hardware side (Src/pin_probe_hw.c): used by the Keys task when built with APP_PIN_PROBE. */
void PinProbe_HwInit(void);
void PinProbe_HwStep(void);          /* call every 1 ms */

void PinProbe_Init(PinProbe *p, uint8_t n);
void PinProbe_SetName(PinProbe *p, uint8_t i, const char *name);

/* One scan step: line `drive` was driven low, `low_mask` bit j = line j reads low (j != drive). */
void PinProbe_Feed(PinProbe *p, uint8_t drive, uint8_t low_mask);

#endif
