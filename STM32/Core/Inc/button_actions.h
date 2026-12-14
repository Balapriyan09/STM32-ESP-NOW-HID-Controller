/*
 * button_actions.h - maps debounced keys (12 matrix keys + PB4 + PB5 + PC14 + PC15)
 * to configurable transmitter / menu functions.
 *
 * Button ids: 0..11 = keypad K1..K12, 12 = PB4, 13 = PB5,
 *             14 = PC14 (switch SW7), 15 = PC15 (switch SW8).
 *             PC14/PC15 default to the momentary functions SW7/SW8, i.e.
 *             a toggle switch to GND reports its real position.
 *
 * Matrix key 10 (K11) is additionally the shared RC <-> Bluetooth mode key (hold 2 s). In RC mode its own
 * assigned function is then performed on RELEASE (momentary SW functions: on press) and skipped when the hold
 * is accepted as a mode request.
 *
 * Hard-wired (not re-assignable) so the UI can never be locked out:
 *   PB4 long press -> MENU,   PB5 long press -> HOME.
 * PB4 / PB5 act on release (so a long press does not also fire the
 * short function). Keypad keys act on press and auto-repeat when the
 * assigned function is repeatable.
 */
#ifndef BUTTON_ACTIONS_H
#define BUTTON_ACTIONS_H

#include <stdint.h>
#include <stdbool.h>
#include "matrix_scanner.h"
#include "gpio_buttons.h"

#define BTN_ID_COUNT       16U
#define BTN_ID_PB4         12U
#define BTN_ID_PB5         13U
#define BTN_ID_PC14        14U
#define BTN_ID_PC15        15U

typedef enum
{
    BTN_FUNC_NONE = 0,
    BTN_FUNC_UI_MENU,
    BTN_FUNC_UI_UP,
    BTN_FUNC_UI_DOWN,
    BTN_FUNC_UI_DEC,
    BTN_FUNC_UI_INC,
    BTN_FUNC_UI_OK,
    BTN_FUNC_UI_BACK,
    BTN_FUNC_UI_HOME,
    BTN_FUNC_TRIM_ROLL_DEC,
    BTN_FUNC_TRIM_ROLL_INC,
    BTN_FUNC_TRIM_PITCH_DEC,
    BTN_FUNC_TRIM_PITCH_INC,
    BTN_FUNC_TRIM_THR_DEC,
    BTN_FUNC_TRIM_THR_INC,
    BTN_FUNC_TRIM_YAW_DEC,
    BTN_FUNC_TRIM_YAW_INC,
    BTN_FUNC_SW1, BTN_FUNC_SW2, BTN_FUNC_SW3,       /* momentary */
    BTN_FUNC_SW4, BTN_FUNC_SW5, BTN_FUNC_SW6,
    BTN_FUNC_SW1_TOGGLE, BTN_FUNC_SW2_TOGGLE,       /* latching  */
    BTN_FUNC_SW3_TOGGLE, BTN_FUNC_SW4_TOGGLE,
    BTN_FUNC_SW5_TOGGLE, BTN_FUNC_SW6_TOGGLE,
    BTN_FUNC_FLIGHT_MODE_NEXT,
    /* appended (not inserted): numbers saved in settings keep their meaning */
    BTN_FUNC_SW7, BTN_FUNC_SW8,                     /* momentary */
    BTN_FUNC_SW7_TOGGLE, BTN_FUNC_SW8_TOGGLE,       /* latching  */
    BTN_FUNC_MODE_SWITCH,                           /* hold 2 s: RC <-> Bluetooth HID mode (keypad keys only) */
    BTN_FUNC_COUNT
} Button_Function;

#define BTN_REPEAT_START_MS   450U
#define BTN_REPEAT_PERIOD_MS  100U

void ButtonActions_Init(void);

void ButtonActions_DefaultAssignments(uint8_t func[BTN_ID_COUNT]);
bool ButtonActions_SetAssignments(const uint8_t func[BTN_ID_COUNT]);
void ButtonActions_GetAssignments(uint8_t func[BTN_ID_COUNT]);
const char *ButtonActions_FunctionName(uint8_t func);

void ButtonActions_OnMatrixEvent(const Matrix_Event *ev, uint32_t now_ms);
void ButtonActions_OnButtonEvent(const Button_Event *ev, uint32_t now_ms);
void ButtonActions_Tick(uint32_t now_ms);

/* Packed switch bits 0..5 for the RC frame (lock-free read). */
uint8_t  ButtonActions_GetSwitchBits(void);
/* Raw debounced pressed state, bits 0..14 (for monitoring). */
uint16_t ButtonActions_GetKeyMask(void);
/* Bluetooth mode only (Bluetooth task): debounced mask for the HID report. Same as GetKeyMask() except that the
 * five d-pad bits are removed while the Bluetooth Main Menu is active, before the first screen sync, and for a
 * d-pad key held across a Home <-> Menu change (until it is released). Lock-free, one 32-bit word + s_down. */
uint16_t ButtonActions_GetPadKeyMask(void);
uint8_t  ButtonActions_GetFlightMode(void);     /* 0..2 */
bool     ButtonActions_FlightModeActive(void);
void     ButtonActions_ClearLatches(void);

#endif
