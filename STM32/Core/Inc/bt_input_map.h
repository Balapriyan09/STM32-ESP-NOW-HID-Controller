/*
 * bt_input_map.h - Bluetooth-mode-only input mapping (pure C, no HAL / RTOS, host-testable).
 *
 * Translates the DEBOUNCED key mask kept by button_actions.c (internal ids: 0..11 = keypad,
 * 12 = PB4, 13 = PB5, 14 = PC14, 15 = PC15) into
 *   (a) Bluetooth LOGICAL ids   (keypad 0..11 unchanged, PB4/PB5/PC14/PC15 -> 140..143)
 *   (b) the gamepad button bitmap carried in BtJoystick.buttons.
 *
 * Used ONLY by the Bluetooth task (BuildJoystick / DrawHome) and by the Bluetooth branch of
 * button_actions.c. The RC path never calls into this module. The internal ids 12..15 are NOT renamed.
 *
 * Numbering note: every matrix number in this file is the 0-based key id used all through the firmware
 * (id 0 = K1 ... id 11 = K12). The requested IDs 1, 2, 4 and 11 refer to these internal key IDs.
 */
#ifndef BT_INPUT_MAP_H
#define BT_INPUT_MAP_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- logical ids of the four independent GPIO inputs (Bluetooth mode) ---- */
#define BT_LID_PB4        140U   /* independent left-trigger DOWN switch */
#define BT_LID_PB5        141U   /* independent right-trigger DOWN switch */
#define BT_LID_PC14       142U   /* Home <-> Main Menu navigation                         */
#define BT_LID_PC15       143U   /* independent gamepad button                            */
#define BT_LID_INVALID    0xFFFFU

/* internal ids (button_actions.h BTN_ID_*), repeated here to keep this module dependency free */
#define BT_INT_PB4        12U
#define BT_INT_PB5        13U
#define BT_INT_PC14       14U
#define BT_INT_PC15       15U

/* ---- keypad ids used by the gamepad mapping (0-based) ---- */
#define BT_KEY_DPAD_LEFT      0U
#define BT_KEY_DPAD_UP        3U
#define BT_KEY_DPAD_DOWN      9U
#define BT_KEY_DPAD_CENTER    6U
#define BT_KEY_DPAD_RIGHT     7U
#define BT_KEY_LTRIG_UP       11U    /* independent left-trigger UP switch */
#define BT_KEY_RTRIG_UP       2U     /* independent right-trigger UP switch */
#define BT_KEY_SWITCH_1       1U     /* independent switch 1 */
#define BT_KEY_SWITCH_2       4U     /* independent switch 2 */

/* Decision-screen controls override their normal D-pad HID role while confirmation is active. */
#define BT_MODE_KEY_ID        10U    /* hold 2 s: RC <-> Bluetooth (existing OM_HOLD_MS + confirmation) */
#define BT_CONFIRM_OK_KEY     BT_KEY_DPAD_CENTER /* matrix 6: confirm OK while decision screen is active */
#define BT_CONFIRM_BACK_KEY   BT_KEY_DPAD_LEFT   /* matrix 0: cancel/back while decision screen is active */

/* PC14 = the Home <-> Main Menu button (RC AND Bluetooth mode).
 *   0 (default): the PRESS edge toggles once; releasing / holding does nothing (momentary push button).
 *   1          : every debounced edge toggles (maintained two-position switch).
 * With 1 on a push button the menu is only shown while the button is held - that was the previous default. */
#ifndef BT_NAV_BOTH_EDGES
#define BT_NAV_BOTH_EDGES     0
#endif
/* 1 = PC14 also toggles Home/Menu in RC mode (its SW7 momentary bit in the RF frame is unchanged). */
#ifndef BT_NAV_IN_RC
#define BT_NAV_IN_RC          1
#endif

/* Keys 1 and 4 are two independent physical switches. No OR/AND combination is applied. */

/* HID stick layout. HID hosts treat X/Y as the LEFT stick and Z/Rz as the RIGHT stick.
 *   1 (default): physical sticks: left stick (J1) -> X,Y   right stick (J2) -> Z,Rz, whatever the RC mode
 *                (found from the channel sources, so reversal / trim in the channel config still apply).
 *   0          : legacy channel order  roll->X  pitch->Y  throttle->Z  yaw->Rz. */
#ifndef BT_STICK_LAYOUT
#define BT_STICK_LAYOUT       1
#endif
/* Bit n inverts HID axis n of the six sent (0=X 1=Y 2=Z 3=Rz 4=Rx(aux1) 5=Ry(aux2)); stick axes are
 * negated around the centre. Example: 0x0A inverts Y and Rz. Default: none. */
#ifndef BT_AXIS_INVERT_MASK
#define BT_AXIS_INVERT_MASK   0x00U
#endif

/* ---- gamepad button bits (BtJoystick.buttons, bit n = HID button n+1) ----
 * HID descriptor: 16 buttons, six analogue axes. Each physical switch below has its own HID bit.
 *   1..5: D-pad; 6..9: four trigger directions; 10..11: keypad switches 1 and 4; 12: PC15.
 */
#define BT_BTN_DPAD_LEFT      (1U << 0)    /* HID button 1 */
#define BT_BTN_DPAD_UP        (1U << 1)    /* HID button 2 */
#define BT_BTN_DPAD_DOWN      (1U << 2)    /* HID button 3 */
#define BT_BTN_DPAD_CENTER    (1U << 3)    /* HID button 4 */
#define BT_BTN_DPAD_RIGHT     (1U << 4)    /* HID button 5 */
#define BT_BTN_LTRIG_UP       (1U << 5)    /* HID button 6: matrix 11 */
#define BT_BTN_LTRIG_DOWN     (1U << 6)    /* HID button 7: PB4 / logical 140 */
#define BT_BTN_RTRIG_UP       (1U << 7)    /* HID button 8: matrix 2 */
#define BT_BTN_RTRIG_DOWN     (1U << 8)    /* HID button 9: PB5 / logical 141 */
#define BT_BTN_SWITCH_1       (1U << 9)    /* HID button 10: matrix 1 */
#define BT_BTN_SWITCH_2       (1U << 10)   /* HID button 11: matrix 4 */
#define BT_BTN_PC15           (1U << 11)   /* HID button 12 */
#define BT_BTN_EXTRA_SHIFT    12U          /* optional BT_PAD_KEY_IDS extras: buttons 13..16 */
#define BT_BTN_EXTRA_COUNT    4U
#define BT_BTN_USED_MASK      0x0FFFU

/* The five d-pad keys. On the Bluetooth HOME screen they are HID buttons 1..5; on the Bluetooth MAIN MENU they
 * are OLED menu actions (never both). */
#define BT_DPAD_KEY_MASK  ((uint16_t)((1U << BT_KEY_DPAD_LEFT) | (1U << BT_KEY_DPAD_UP) |   \
                                      (1U << BT_KEY_DPAD_DOWN) | (1U << BT_KEY_DPAD_CENTER) | \
                                      (1U << BT_KEY_DPAD_RIGHT)))
#define BT_BTN_DPAD_MASK  ((uint16_t)(BT_BTN_DPAD_LEFT | BT_BTN_DPAD_UP | BT_BTN_DPAD_DOWN | \
                                      BT_BTN_DPAD_CENTER | BT_BTN_DPAD_RIGHT))

typedef enum
{
    BT_MENU_NONE = 0,
    BT_MENU_UP,
    BT_MENU_DOWN,
    BT_MENU_LEFT,      /* existing UI "LEFT-" / decrement */
    BT_MENU_RIGHT,     /* existing UI "RIGHT+" / increment */
    BT_MENU_OK
} BtMenuAction;

/* Stick layout (BT_STICK_LAYOUT 1). ch_val = {roll, pitch, throttle, yaw} channel values;
 * src_ch[k] = index (0..3 in that same order) of the channel fed by physical axis k, k = {J1_X, J1_Y, J2_X, J2_Y}
 * (0xFF = unknown). out = HID {X, Y, Z, Rz}. If any entry of src_ch is unknown or duplicated the legacy order is used. */
void BtMap_StickAxes(const int16_t ch_val[4], const uint8_t src_ch[4], int16_t out[4]);

/* Negates (+-1000 range) every axis whose bit is set in 'mask' (bit n = axis n of 6). */
void BtMap_InvertAxes(int16_t axis[6], uint32_t mask);

/* d-pad key id -> menu action (BT_MENU_NONE for every other id). */
BtMenuAction BtMap_DpadMenuAction(uint8_t internal_id);

/* internal id (0..15) -> logical id; BT_LID_INVALID if out of range. Keypad ids map to themselves. */
uint16_t BtMap_LogicalId(uint8_t internal_id);
/* logical id -> internal id; 0xFF if the logical id is unknown. */
uint8_t  BtMap_InternalId(uint16_t logical_id);

/* true when 'internal_id' is an input that carries gamepad meaning in Bluetooth mode. */
bool     BtMap_IsPadInput(uint8_t internal_id);

/* true when the input with this LOGICAL id is pressed in the debounced internal mask. */
bool     BtMap_LogicalDown(uint16_t down_mask, uint16_t logical_id);

/* Debounced internal mask (bit = internal id) -> independent gamepad button bits (BT_BTN_*).
 * Every physical input maps to exactly one button; no trigger or switch combination logic. */
uint16_t BtMap_PadButtons(uint16_t down_mask);

#ifdef __cplusplus
}
#endif

#endif /* BT_INPUT_MAP_H */
