#include "settings_apply.h"
#include "settings_store.h"
#include "settings_apply.h"
#include "control_manager.h"
#include "input_processor.h"
#include "button_actions.h"
#include "radio_manager.h"
#include "buzzer_manager.h"
#include "sh1106.h"
#include "app_tasks.h"

void Settings_ApplySystem(void)
{
    const System_Config *s = Settings_System();
    Input_Calibration cal;
    RadioManager_Config rc;

    for (uint32_t i = 0U; i < INPUT_CAL_AXES; i++) { cal.axis[i] = s->axis[i]; }
    cal.deadzone = s->deadzone;
    if (!InputProcessor_SetCalibration(&cal))
    {
        InputProcessor_SetDefaultCalibration(&cal);
        (void)InputProcessor_SetCalibration(&cal);
    }
    InputProcessor_SetBatteryCal(s->battery_cal_permille);

    rc.channel = s->radio_channel;
    rc.data_rate = s->radio_rate;
    rc.pa_level = s->radio_power;
    RadioManager_SetConfig(&rc);

    BuzzerManager_SetUiSounds(s->ui_sound != 0U);
    SH1106_SetContrast(s->contrast);
    AppTasks_SetLinkTimeout(s->link_loss_ms);
    AppTasks_SetBattery(s->battery_enabled != 0U, s->battery_warn_mv);
}

void Settings_CaptureSystemCalibration(void)
{
    Input_Calibration cal;
    System_Config *s = Settings_SystemMut();

    InputProcessor_GetCalibration(&cal);
    for (uint32_t i = 0U; i < INPUT_CAL_AXES; i++) { s->axis[i] = cal.axis[i]; }
    s->deadzone = cal.deadzone;
}

void Settings_ApplyModel(uint8_t idx)
{
    const Model_Config *m;

    if (idx >= MODEL_COUNT) { return; }
    m = Settings_Model(idx);

    (void)ControlManager_SetMode(m->control_mode);

    for (uint8_t c = 0U; c < CONTROL_CHANNEL_COUNT; c++)
    {
        Control_ChannelConfig cc;
        cc.source   = (Control_InputSource)m->src[c];
        cc.reversed = m->rev[c];
        cc.trim     = m->trim[c];
        cc.minimum  = m->vmin[c];
        cc.maximum  = m->vmax[c];
        if (!ControlManager_SetChannelConfig((Control_Channel)c, &cc))
        {
            /* corrupt record: fall back to defaults for this channel */
            Model_Config d;
            Settings_DefaultModel(&d, idx);
            cc.source = (Control_InputSource)d.src[c]; cc.reversed = 0U;
            cc.trim = 0; cc.minimum = d.vmin[c]; cc.maximum = d.vmax[c];
            (void)ControlManager_SetChannelConfig((Control_Channel)c, &cc);
        }
    }

    {
        Control_Failsafe fs;
        fs.mode = m->failsafe_mode;
        for (uint8_t c = 0U; c < CONTROL_CHANNEL_COUNT; c++) { fs.safe[c] = m->safe[c]; }
        if (!ControlManager_SetFailsafe(&fs))
        {
            fs.mode = (uint8_t)CONTROL_FAILSAFE_STOP_TX;
            for (uint8_t c = 0U; c < CONTROL_CHANNEL_COUNT; c++) { fs.safe[c] = 0; }
            (void)ControlManager_SetFailsafe(&fs);
        }
    }

    if (!ButtonActions_SetAssignments(m->btn))
    {
        uint8_t d[BTN_ID_COUNT];
        ButtonActions_DefaultAssignments(d);
        (void)ButtonActions_SetAssignments(d);
    }

    AppTasks_SetArmSwitch(m->arm_switch);
    Settings_SetActiveModel(idx);
}

void Settings_CaptureModel(uint8_t idx)
{
    Model_Config *m;

    if (idx >= MODEL_COUNT) { return; }
    m = Settings_ModelMut(idx);

    m->control_mode = ControlManager_GetMode();

    for (uint8_t c = 0U; c < CONTROL_CHANNEL_COUNT; c++)
    {
        Control_ChannelConfig cc;
        if (ControlManager_GetChannelConfig((Control_Channel)c, &cc))
        {
            m->src[c] = (uint8_t)cc.source;
            m->rev[c] = cc.reversed;
            m->trim[c] = cc.trim;
            m->vmin[c] = cc.minimum;
            m->vmax[c] = cc.maximum;
        }
    }
    {
        Control_Failsafe fs;
        ControlManager_GetFailsafe(&fs);
        m->failsafe_mode = fs.mode;
        for (uint8_t c = 0U; c < CONTROL_CHANNEL_COUNT; c++) { m->safe[c] = fs.safe[c]; }
    }
    ButtonActions_GetAssignments(m->btn);
}
