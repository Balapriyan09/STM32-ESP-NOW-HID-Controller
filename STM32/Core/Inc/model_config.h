/*
 * model_config.h - persistent configuration records
 */
#ifndef MODEL_CONFIG_H
#define MODEL_CONFIG_H

#include <stdint.h>
#include "input_processor.h"
#include "control_manager.h"
#include "button_actions.h"

#define MODEL_COUNT        8U
#define MODEL_NAME_LEN     10U

typedef struct
{
    char     name[MODEL_NAME_LEN + 1U];
    uint8_t  control_mode;                      /* 1..4                    */
    uint8_t  arm_switch;                        /* 0 = off, 1..8 = SWn     */
    uint8_t  failsafe_mode;                     /* Control_FailsafeMode    */
    uint8_t  src[CONTROL_CHANNEL_COUNT];
    uint8_t  rev[CONTROL_CHANNEL_COUNT];
    int16_t  trim[CONTROL_CHANNEL_COUNT];
    int16_t  vmin[CONTROL_CHANNEL_COUNT];
    int16_t  vmax[CONTROL_CHANNEL_COUNT];
    int16_t  safe[CONTROL_CHANNEL_COUNT];
    uint8_t  btn[BTN_ID_COUNT];
} Model_Config;

typedef struct
{
    uint8_t  active_model;
    uint8_t  radio_channel;                     /* 0..125                  */
    uint8_t  radio_rate;                        /* NRF24_DataRate          */
    uint8_t  radio_power;                       /* NRF24_PaLevel           */
    uint8_t  contrast;
    uint8_t  screen_timeout_idx;                /* see ui_manager          */
    uint8_t  ui_sound;
    uint8_t  key_click;
    uint8_t  battery_enabled;
    uint8_t  refresh_idx;                       /* 0=20 fps, 1=10 fps, 2=5 fps (was reserved; 0 = old default) */
    uint16_t battery_warn_mv;
    uint16_t battery_cal_permille;
    uint16_t link_loss_ms;
    uint16_t deadzone;
    Input_AxisCal axis[INPUT_CAL_AXES];
} System_Config;

#endif
