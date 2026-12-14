#ifndef BOARD_KEYMAP_H
#define BOARD_KEYMAP_H

/*
 * ============================================================
 * board_keymap.h - how the keys are NUMBERED and what they DO
 *
 * (board_pins.h says which MCU pin each wire is on; this file says
 *  which key id each switch is and which function it triggers.)
 *
 * Key ids are K1..K12 (0..11 in code) as printed on the keypad:
 *
 *        COL0   COL1   COL2          scan position = row * 3 + col
 * ROW0    K1     K2     K3
 * ROW1    K4     K5     K6
 * ROW2    K7     K8     K9
 * ROW3    K10    K11    K12
 * ============================================================
 */

/* ---- A. keypad: scan position -> key id ---------------------------------
 * Position p = row*3 + col as wired in board_pins.h. The value is the key id
 * (0 = K1 ... 11 = K12) that this switch should report. It must be a
 * permutation of 0..11 (tools/check_pins.py and the firmware verify that).
 *
 * Default: identity. If the keypad's wires are mixed up and you do not want to
 * change board_pins.h, correct the numbering here instead. Example: if the key
 * printed K2 is scanned as position 4 and the one printed K5 as position 1,
 * swap those two entries.
 * Easiest way to get it right: run the guided LEARN mode (docs/PIN_MAPPING_GUIDE.md). */
#ifndef BOARD_MATRIX_KEYMAP
#define BOARD_MATRIX_KEYMAP { 0,  1,  2,       \
                              3,  4,  5,       \
                              6,  7,  8,       \
                              9, 10, 11 }
#endif

/* ---- B. rotary encoder ---------------------------------------------------
 * Menu moves the wrong way  -> BOARD_ENC_REVERSE 1
 * One click skips 2 items / needs 2 clicks -> set ROTARY_HALF_STEP (rotary_encoder.h)
 * A and B wires swapped is the same as reversing: use either. */
#ifndef BOARD_ENC_SWAP_AB
#define BOARD_ENC_SWAP_AB       0
#endif
#ifndef BOARD_ENC_REVERSE
#define BOARD_ENC_REVERSE       0
#endif

/* ---- C. default key functions (used at first start and after "reset") ----
 * Existing saved models keep their own assignments (SWITCHES / KEYS menu).
 *
 * BOARD_NAV_PRESET 0 = original layout (kept so documented behaviour and tests stay valid)
 *                  1 = classic d-pad:  K2 UP, K8 DOWN, K4 LEFT, K6 RIGHT, K5 OK,
 *                      K1 MENU, K3 BACK, K7 HOME, K9..K12 = SW1..SW4 latching
 * Or write your own table in section D.
 *
 * K12 (preset 0) = BTN_FUNC_MODE_SWITCH: hold 2 s to switch RC <-> Bluetooth HID mode
 * (with on-screen confirmation). Preset 1 uses K12 as SW4, so there the function is not
 * assigned by default: pick "MODE SW" for a free keypad key in the KEYS menu. The function
 * only works on keypad keys K1..K12 (PB4/PB5 have their own hard-wired long presses). */
#ifndef BOARD_NAV_PRESET
#define BOARD_NAV_PRESET        0
#endif

#if BOARD_NAV_PRESET == 0
#define BOARD_DEFAULT_KEY_FUNCS {                                                  \
    BTN_FUNC_UI_MENU,    BTN_FUNC_UI_UP,      BTN_FUNC_UI_BACK,                   \
    BTN_FUNC_UI_DEC,     BTN_FUNC_UI_OK,      BTN_FUNC_UI_INC,                    \
    BTN_FUNC_UI_DOWN,    BTN_FUNC_SW1_TOGGLE, BTN_FUNC_SW2_TOGGLE,                \
    BTN_FUNC_SW3_TOGGLE, BTN_FUNC_SW4_TOGGLE, BTN_FUNC_MODE_SWITCH }
#elif BOARD_NAV_PRESET == 1
#define BOARD_DEFAULT_KEY_FUNCS {                                                  \
    BTN_FUNC_UI_MENU,    BTN_FUNC_UI_UP,      BTN_FUNC_UI_BACK,                   \
    BTN_FUNC_UI_DEC,     BTN_FUNC_UI_OK,      BTN_FUNC_UI_INC,                    \
    BTN_FUNC_UI_HOME,    BTN_FUNC_UI_DOWN,    BTN_FUNC_SW1_TOGGLE,                \
    BTN_FUNC_SW2_TOGGLE, BTN_FUNC_SW3_TOGGLE, BTN_FUNC_SW4_TOGGLE }
#else
#error "BOARD_NAV_PRESET must be 0 or 1 (or define BOARD_DEFAULT_KEY_FUNCS yourself)"
#endif

/* ---- D. independent buttons / switches: PB4, PB5, PC14, PC15 (BTN1, BTN2, SW7, SW8)
 * PB4 long press = MENU and PB5 long press = HOME are hard-wired in the firmware
 * (they cannot be re-assigned, so the UI can never be locked out). */
#ifndef BOARD_DEFAULT_BTN_FUNCS
#define BOARD_DEFAULT_BTN_FUNCS { BTN_FUNC_UI_OK, BTN_FUNC_UI_BACK, BTN_FUNC_SW7, BTN_FUNC_SW8 }
#endif

#endif /* BOARD_KEYMAP_H */
