/*
 * pin_debug.h - live view of every keypad / button / encoder input for the debugger.
 *
 * In STM32CubeIDE: Run > Debug, then the "Live Expressions" view, add  g_pin_dbg  (and
 * g_pin_probe in learn mode) and expand it. Values refresh while the target runs
 * (Window > Preferences > Run/Debug > Live Expressions: set the refresh rate).
 *
 * Bit / index conventions
 *   "pressed" bits: 1 = pressed (already inverted from the active-low pins)
 *   key ids       : 0..11 = K1..K12 (as numbered by board/board_keymap.h)
 *   btn bits      : bit0 PB4(BTN1)  bit1 PB5(BTN2)  bit2 PC14(SW7)  bit3 PC15(SW8)
 *   enc_pins      : (B << 1) | A as logic levels (idle = 3 with the pull-ups)
 */
#ifndef PIN_DEBUG_H
#define PIN_DEBUG_H

#include <stdint.h>
#include <stdbool.h>

#define PIN_DBG_NO_KEY   0xFFU

typedef struct
{
    /* --- heartbeat --- */
    uint32_t scan_ticks;          /* +1 per 1 ms Keys-task cycle: must be counting             */
    uint8_t  keymap_ok;           /* 1 = BOARD_MATRIX_KEYMAP is a valid permutation             */

    /* --- raw port inputs (all pins of the port, 1 = pin high) --- */
    uint16_t gpioa_idr;
    uint16_t gpiob_idr;
    uint16_t gpioc_idr;

    /* --- keypad --- */
    uint8_t  matrix_raw[4];       /* per ROW: pressed COLUMN bits (bit0=COL0), not debounced    */
    uint16_t matrix_pressed;      /* debounced, bit k = key id k (K1 = bit0)                    */
    uint8_t  last_key;            /* key id of the last press/release, 0xFF = none yet          */
    uint8_t  last_key_pos;        /* scan position (row*3+col) of it                            */
    uint8_t  last_key_row;
    uint8_t  last_key_col;
    uint8_t  last_key_down;       /* 1 = last event was a press, 0 = release                    */
    uint32_t key_presses[12];     /* press counter per key id                                   */
    char     last_key_name[4];    /* "K5"                                                       */

    /* --- push buttons / switches --- */
    uint8_t  btn_raw;             /* undebounced pressed bits                                   */
    uint8_t  btn_stable;          /* debounced pressed bits                                     */
    uint8_t  last_btn;            /* 0..3 (see bit order above), 0xFF = none                    */
    uint8_t  last_btn_event;      /* 0 press, 1 release, 2 long press                           */
    uint32_t btn_presses[4];

    /* --- encoder --- */
    uint8_t  enc_pins;            /* (B<<1)|A                                                    */
    int32_t  enc_pos;             /* detents, clockwise = +                                      */
    int8_t   enc_last_dir;        /* +1 / -1                                                     */
    uint32_t enc_illegal;         /* rejected (bouncing / skipped) transitions                   */

    /* --- what the key did --- */
    uint8_t  last_func_id;        /* button id 0..15 (0..11 keypad, 12 PB4, 13 PB5, 14 PC14, 15 PC15) */
    uint8_t  last_func;           /* Button_Function that was triggered                          */
    const char *last_func_name;   /* e.g. "UP", "OK", "SW1 TGL"                                  */
    uint8_t  last_ui_cmd;         /* UiCmdType delivered to the OLED UI                          */
    uint32_t ui_cmd_count;
} PinDebug;

extern volatile PinDebug g_pin_dbg;

void PinDebug_Init(bool keymap_ok);

/* Called every Keys-task cycle with the raw register values. */
void PinDebug_Sample(uint16_t idr_a, uint16_t idr_b, uint16_t idr_c,
                     uint8_t enc_pins, uint8_t btn_raw, uint8_t btn_stable,
                     uint32_t enc_illegal);

void PinDebug_MatrixRaw(uint8_t row, uint8_t cols_pressed);
void PinDebug_OnKey(uint8_t pos, uint8_t key_id, bool down, uint16_t pressed_mask);
void PinDebug_OnButton(uint8_t button, uint8_t event);
void PinDebug_OnEncoder(int8_t dir);
void PinDebug_OnFunc(uint8_t button_id, uint8_t func, const char *name);
void PinDebug_OnUiCmd(uint8_t cmd);

#endif
