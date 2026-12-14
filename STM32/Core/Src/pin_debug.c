/*
 * pin_debug.c - see pin_debug.h. A few plain stores per call; no critical sections (debug view only).
 */
#include "pin_debug.h"
#include <string.h>

volatile PinDebug g_pin_dbg;

void PinDebug_Init(bool keymap_ok)
{
    (void)memset((void *)&g_pin_dbg, 0, sizeof(g_pin_dbg));
    g_pin_dbg.keymap_ok = keymap_ok ? 1U : 0U;
    g_pin_dbg.last_key = PIN_DBG_NO_KEY;
    g_pin_dbg.last_btn = PIN_DBG_NO_KEY;
    g_pin_dbg.last_func_id = PIN_DBG_NO_KEY;
    g_pin_dbg.last_func_name = "-";
    g_pin_dbg.last_key_name[0] = '-';
}

void PinDebug_Sample(uint16_t idr_a, uint16_t idr_b, uint16_t idr_c,
                     uint8_t enc_pins, uint8_t btn_raw, uint8_t btn_stable,
                     uint32_t enc_illegal)
{
    g_pin_dbg.scan_ticks++;
    g_pin_dbg.gpioa_idr = idr_a;
    g_pin_dbg.gpiob_idr = idr_b;
    g_pin_dbg.gpioc_idr = idr_c;
    g_pin_dbg.enc_pins = enc_pins;
    g_pin_dbg.btn_raw = btn_raw;
    g_pin_dbg.btn_stable = btn_stable;
    g_pin_dbg.enc_illegal = enc_illegal;
}

void PinDebug_MatrixRaw(uint8_t row, uint8_t cols_pressed)
{
    if (row < 4U) { g_pin_dbg.matrix_raw[row] = cols_pressed; }
}

void PinDebug_OnKey(uint8_t pos, uint8_t key_id, bool down, uint16_t pressed_mask)
{
    g_pin_dbg.matrix_pressed = pressed_mask;
    g_pin_dbg.last_key = key_id;
    g_pin_dbg.last_key_pos = pos;
    g_pin_dbg.last_key_row = (uint8_t)(pos / 3U);
    g_pin_dbg.last_key_col = (uint8_t)(pos % 3U);
    g_pin_dbg.last_key_down = down ? 1U : 0U;
    if (down && (key_id < 12U)) { g_pin_dbg.key_presses[key_id]++; }

    /* "K1".."K12" */
    {
        uint8_t n = (uint8_t)(key_id + 1U);
        char *d = (char *)g_pin_dbg.last_key_name;
        d[0] = 'K';
        if (n >= 10U) { d[1] = '1'; d[2] = (char)('0' + (n - 10U)); d[3] = '\0'; }
        else          { d[1] = (char)('0' + n); d[2] = '\0'; d[3] = '\0'; }
    }
}

void PinDebug_OnButton(uint8_t button, uint8_t event)
{
    g_pin_dbg.last_btn = button;
    g_pin_dbg.last_btn_event = event;
    if ((event == 0U) && (button < 4U)) { g_pin_dbg.btn_presses[button]++; }
}

void PinDebug_OnEncoder(int8_t dir)
{
    g_pin_dbg.enc_last_dir = dir;
    g_pin_dbg.enc_pos += dir;
}

void PinDebug_OnFunc(uint8_t button_id, uint8_t func, const char *name)
{
    g_pin_dbg.last_func_id = button_id;
    g_pin_dbg.last_func = func;
    g_pin_dbg.last_func_name = name;
}

void PinDebug_OnUiCmd(uint8_t cmd)
{
    g_pin_dbg.last_ui_cmd = cmd;
    g_pin_dbg.ui_cmd_count++;
}
