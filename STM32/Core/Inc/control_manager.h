/*
 * control_manager.h
 *
 *  Created on: Oct 10, 2026
 *      Author: Balapriyan
 */
#ifndef CONTROL_MANAGER_H
#define CONTROL_MANAGER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "input_processor.h"

typedef enum
{
    CONTROL_CHANNEL_ROLL = 0,
    CONTROL_CHANNEL_PITCH,
    CONTROL_CHANNEL_THROTTLE,
    CONTROL_CHANNEL_YAW,
    CONTROL_CHANNEL_AUX1,
    CONTROL_CHANNEL_AUX2,

    CONTROL_CHANNEL_COUNT
} Control_Channel;

/* Existing values preserved; AUX2 pot (PB0) appended. */
typedef enum
{
    INPUT_SRC_NONE = 0,
    INPUT_SRC_JOY1_X,
    INPUT_SRC_JOY1_Y,
    INPUT_SRC_JOY2_X,
    INPUT_SRC_JOY2_Y,
    INPUT_SRC_POT,
    INPUT_SRC_AUX2,

    INPUT_SRC_COUNT
} Control_InputSource;

typedef struct
{
    Control_InputSource source;
    uint8_t reversed;
    int16_t trim;
    int16_t minimum;     /* lower endpoint */
    int16_t maximum;     /* upper endpoint */
} Control_ChannelConfig;

/* Wire-compatible control values (RCProtocol frame v2). */
typedef struct
{
    int16_t roll;
    int16_t pitch;
    int16_t throttle;
    int16_t yaw;
    int16_t aux1;
    int16_t aux2;
    uint8_t switches;    /* bits 0..7 = SW1..SW8 */
} Control_State;

typedef enum
{
    CONTROL_FAILSAFE_STOP_TX = 0,   /* silence -> receiver failsafe (default) */
    CONTROL_FAILSAFE_SAFE_VALUES    /* keep sending configured safe values    */
} Control_FailsafeMode;

typedef struct
{
    uint8_t mode;                                  /* Control_FailsafeMode */
    int16_t safe[CONTROL_CHANNEL_COUNT];
} Control_Failsafe;

#define CONTROL_TRIM_LIMIT   250
#define CONTROL_TRIM_STEP    5

void ControlManager_Init(void);
void ControlManager_Update(const Input_State *input);
const Control_State *ControlManager_GetState(void);

/* Thread-safe configuration access */
bool ControlManager_SetChannelConfig(Control_Channel channel,
                                     const Control_ChannelConfig *config);
bool ControlManager_GetChannelConfig(Control_Channel channel,
                                     Control_ChannelConfig *config);
void ControlManager_RestoreDefaults(void);

/* Stick mode 1..4 (rewrites sources of roll/pitch/throttle/yaw only) */
bool    ControlManager_SetMode(uint8_t mode);
uint8_t ControlManager_GetMode(void);

/* Trim by +/- steps; clamps to +/-CONTROL_TRIM_LIMIT. Thread safe. */
bool ControlManager_AdjustTrim(Control_Channel channel, int16_t delta);
void ControlManager_ResetTrims(void);

/* Failsafe policy */
bool ControlManager_SetFailsafe(const Control_Failsafe *fs);
void ControlManager_GetFailsafe(Control_Failsafe *fs);
/* Build the frame used when inputs are invalid (safe values + switches). */
void ControlManager_BuildSafeState(Control_State *out, uint8_t switches);

/* Thread-safe copy of the last computed state. */
void ControlManager_GetSnapshot(Control_State *out);

#ifdef __cplusplus
}
#endif

#endif /* CONTROL_MANAGER_H */
