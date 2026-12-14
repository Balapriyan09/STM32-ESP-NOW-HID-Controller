/*
 * bluetooth_task.h - RTOS wiring for the Bluetooth HID mode. NEW MODULE.
 *
 * One low-priority task (APP_PRIO_BLUETOOTH, below the Buzzer, above Diag) that
 *   - runs the operating-mode state machine (operating_mode.c),
 *   - owns the ESP32 UART (bluetooth_uart.c) and the frame parser,
 *   - streams the existing, already-processed Control_State at 125 Hz while in BT mode.
 *
 * In RC mode the task is blocked on a task notification with an infinite timeout:
 * it never runs unless the mode key was held for 2 s. It reads Control_State through
 * the existing ControlManager_GetSnapshot() (the only existing API it touches, and only
 * in Bluetooth mode); it never writes to any RC data structure.
 *
 * Integration points (each is a one- or two-line hook into an existing module):
 *   BtTask_Start()          app_boot.c            after AppTasks_Start()
 *   BtTask_PostLongPress()  button_actions.c      mode key held 2 s (Keys task)
 *   BtTask_UiCommand()      ui_manager.c          top of UIManager_HandleCommand() (UI task)
 *   BtTask_ScreenNeeded()   ui_manager.c          keeps the screen on during transitions
 *   BtTask_DrawOverlay()    ui_manager.c          start of Render()
 *   BtTask_UseBtHome()/DrawHome()  ui_manager.c   home page while in Bluetooth mode
 */
#ifndef BLUETOOTH_TASK_H
#define BLUETOOTH_TASK_H

#include <stdint.h>
#include <stdbool.h>
#include "operating_mode.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Gamepad buttons 1..12 are the fixed Bluetooth mapping of bt_input_map.h (d-pad, four trigger directions,
 * independent keypad IDs 1 and 4, PC15); RC switch bits SW1..SW8 are NOT sent in Bluetooth mode.
 * Buttons 13..16 are unused by default. To expose further keypad keys there, list up to 4 ids
 * (0 = K1 ... 11 = K12; 0xFF = unused). NEVER list a key that already has a gamepad function
 * (bt_input_map.h) or is the mode key (id 10). */
#ifndef BT_PAD_KEY_IDS
#define BT_PAD_KEY_IDS  { 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU }
#endif

bool BtTask_Start(void);                       /* before osKernelStart(), after AppTasks_Start() */

void BtTask_PostLongPress(void);               /* any task, non-blocking */

/* Keys-task side: read-only views of the mode controller (single volatile byte). All false in RC mode. */
bool BtTask_PadActive(void);                   /* gamepad is live: BT or the "back to RC?" confirmation */
bool BtTask_PadNavActive(void);                /* steady Bluetooth mode (PC14 Home/Menu allowed)        */
bool BtTask_PadConfirmPending(void);           /* "SWITCH TO RC MODE?" screen is up                    */

/* UI-task side */
bool BtTask_UiCommand(uint8_t ui_cmd_type);    /* true = command consumed by the mode controller */
bool BtTask_ScreenNeeded(void);                /* overlay/transition active: keep the OLED on    */
bool BtTask_DrawOverlay(uint32_t now_ms);      /* true = full-screen overlay drawn (skip page)   */
bool BtTask_UseBtHome(void);                   /* true = draw the Bluetooth home instead of HOME */
void BtTask_DrawHome(uint32_t now_ms);

/* Diagnostics (Live Expressions) */
typedef struct
{
    uint32_t wakeups;
    uint32_t joystick_sent;
    uint32_t joystick_skipped_busy;
    uint32_t frames_rx;
    uint32_t stack_free_words;
    uint32_t last_stream_exec_us;
    uint32_t max_stream_exec_us;
} BtTaskStats;

extern volatile BtTaskStats g_bt_task;

#ifdef __cplusplus
}
#endif

#endif /* BLUETOOTH_TASK_H */
