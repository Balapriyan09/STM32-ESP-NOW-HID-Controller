/*
 * ui_cmd.h - commands delivered from the input layer to the UI task
 * through a bounded queue (non-blocking producers).
 */
#ifndef UI_CMD_H
#define UI_CMD_H

#include <stdint.h>
#include <stdbool.h>

typedef enum
{
    UI_CMD_NONE = 0,
    UI_CMD_UP,
    UI_CMD_DOWN,
    UI_CMD_DEC,         /* left / decrement */
    UI_CMD_INC,         /* right / increment */
    UI_CMD_OK,
    UI_CMD_BACK,
    UI_CMD_HOME,
    UI_CMD_MENU,
    UI_CMD_ENCODER,     /* value = signed detent count */
    UI_CMD_TRIM,        /* value = channel index (popup) */
    UI_CMD_BT_NAV       /* PC14 (logical id 142), RC and Bluetooth mode: toggle Home <-> Main Menu */
} UiCmdType;

typedef struct
{
    uint8_t type;       /* UiCmdType */
    int16_t value;
} UiCmd;

/* Implemented by the application layer (app_tasks.c). Never blocks. */
bool UiCmd_Post(const UiCmd *cmd);

#endif
