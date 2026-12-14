/*
 * ui_manager.h
 *
 *  Created on: Oct 12, 2026
 *      Author: Balapriyan
 *
 * Event-driven menu UI for the 128x64 SH1106 display. Input arrives as
 * UiCmd items (encoder / keypad / buttons) from the Keys task; the UI
 * task calls UIManager_HandleCommand() for each and UIManager_Update()
 * once per wake-up. Drawing only touches the framebuffer; the SH1106
 * driver sends changed page spans asynchronously.
 */
#ifndef UI_MANAGER_H
#define UI_MANAGER_H

#include <stdint.h>
#include <stdbool.h>
#include "input_processor.h"
#include "control_manager.h"
#include "app_tasks.h"
#include "ui_cmd.h"

typedef enum
{
    UI_PAGE_HOME = 0,
    UI_PAGE_MODEL_MANAGEMENT,
    UI_PAGE_MODEL_SETUP,
    UI_PAGE_INPUT_CALIBRATION,
    UI_PAGE_CHANNEL_MONITOR,
    UI_PAGE_RADIO_RECEIVER,
    UI_PAGE_FAILSAFE_SAFETY,
    UI_PAGE_DISPLAY_SOUND,
    UI_PAGE_SYSTEM_SETTINGS,
    UI_PAGE_DIAGNOSTICS,
    UI_PAGE_TRIM_ALERTS,
    UI_PAGE_SWITCH_STATUS,
    UI_PAGE_MENU,

    UI_PAGE_COUNT
} UI_Page;

typedef struct
{
    Input_State   input;
    Control_State control;
    AppStatus     status;
    uint16_t      key_mask;        /* debounced pressed keys, bits 0..14 */
    uint8_t       flight_mode;     /* 0..2                               */
    bool          flight_mode_active;
    uint8_t       model_idx;
} UI_Context;

void UIManager_Init(void);

/* Boot screen (drawn into the framebuffer only, caller flushes). */
void UIManager_BootUpdate(const char *stage, uint8_t progress_pct,
                          bool complete, uint32_t now_ms);

void UIManager_HandleCommand(const UiCmd *cmd, uint32_t now_ms);

/* Authoritative Home / non-Home page state (s_page). Read-only, single aligned word, callable from any task.
 * Bluetooth mode: Home = gamepad screen (d-pad -> HID), every other page = menu (d-pad -> menu commands). */
bool UIManager_IsHomePage(void);

/* Returns true if a frame was rendered. Never blocks. */
bool UIManager_Update(const UI_Context *context, uint32_t now_ms);

UI_Page UIManager_GetPage(void);

#endif
