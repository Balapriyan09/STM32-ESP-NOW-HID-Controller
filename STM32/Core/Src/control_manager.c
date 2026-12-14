/*
 * control_manager.c
 *
 *  Created on: Oct 10, 2026
 *      Author: Balapriyan
 *
 * Update() runs in the Control task only. Configuration writers (UI,
 * button actions) bump s_cfg_version inside a short critical section;
 * the Control task re-copies the configuration only when the version
 * changed, so steady-state operation uses NO critical section.
 */
#include "control_manager.h"
#include "rtos_glue.h"

typedef struct
{
    Control_ChannelConfig ch[CONTROL_CHANNEL_COUNT];
    Control_Failsafe      fs;
    uint8_t               mode;
} Cfg;

static Cfg               s_cfg;                 /* authoritative   */
static volatile uint32_t s_cfg_version = 1U;

static Cfg               s_cache;               /* Control task    */
static uint32_t          s_cache_version;

static Control_State     s_state;               /* Control task    */
static Control_State     s_published;           /* critical-copied */

static int16_t ClampValue(int32_t value, int16_t lo, int16_t hi)
{
    if (value < lo) { return lo; }
    if (value > hi) { return hi; }
    return (int16_t)value;
}

static int16_t GetSourceValue(const Input_State *in, Control_InputSource s)
{
    switch (s)
    {
        case INPUT_SRC_JOY1_X: return in->joy1_x;
        case INPUT_SRC_JOY1_Y: return in->joy1_y;
        case INPUT_SRC_JOY2_X: return in->joy2_x;
        case INPUT_SRC_JOY2_Y: return in->joy2_y;
        case INPUT_SRC_POT:
            return (int16_t)(((uint32_t)in->pot * 1000U) / 4095U);
        case INPUT_SRC_AUX2:
            return (int16_t)(((uint32_t)in->aux2 * 1000U) / 4095U);
        case INPUT_SRC_NONE:
        default:
            return 0;
    }
}

static int16_t GetSourceMinimum(Control_InputSource s)
{
    switch (s)
    {
        case INPUT_SRC_JOY1_X: case INPUT_SRC_JOY1_Y:
        case INPUT_SRC_JOY2_X: case INPUT_SRC_JOY2_Y:
            return -1000;
        default:
            return 0;
    }
}

static int16_t GetSourceMaximum(Control_InputSource s)
{
    switch (s)
    {
        case INPUT_SRC_JOY1_X: case INPUT_SRC_JOY1_Y:
        case INPUT_SRC_JOY2_X: case INPUT_SRC_JOY2_Y:
        case INPUT_SRC_POT:    case INPUT_SRC_AUX2:
            return 1000;
        default:
            return 0;
    }
}

static int16_t ApplyChannelConfig(const Input_State *in,
                                  const Control_ChannelConfig *c)
{
    int32_t value;

    if (c->source >= INPUT_SRC_COUNT)
    {
        return c->minimum;
    }

    value = GetSourceValue(in, c->source);

    if (c->reversed != 0U)
    {
        value = (int32_t)GetSourceMinimum(c->source) +
                (int32_t)GetSourceMaximum(c->source) - value;
    }

    value += c->trim;
    return ClampValue(value, c->minimum, c->maximum);
}

/* ---------------- defaults ---------------- */

static void SetSourcesForMode(Cfg *cfg, uint8_t mode)
{
    /* J1 = left stick, J2 = right stick. Mode 2 == original default. */
    Control_InputSource thr, yaw, pit, rol;

    switch (mode)
    {
        case 1:  pit = INPUT_SRC_JOY1_Y; yaw = INPUT_SRC_JOY1_X;
                 thr = INPUT_SRC_JOY2_Y; rol = INPUT_SRC_JOY2_X; break;
        case 3:  pit = INPUT_SRC_JOY1_Y; rol = INPUT_SRC_JOY1_X;
                 thr = INPUT_SRC_JOY2_Y; yaw = INPUT_SRC_JOY2_X; break;
        case 4:  thr = INPUT_SRC_JOY1_Y; rol = INPUT_SRC_JOY1_X;
                 pit = INPUT_SRC_JOY2_Y; yaw = INPUT_SRC_JOY2_X; break;
        case 2:
        default: thr = INPUT_SRC_JOY1_Y; yaw = INPUT_SRC_JOY1_X;
                 pit = INPUT_SRC_JOY2_Y; rol = INPUT_SRC_JOY2_X; mode = 2; break;
    }

    cfg->ch[CONTROL_CHANNEL_ROLL].source     = rol;
    cfg->ch[CONTROL_CHANNEL_PITCH].source    = pit;
    cfg->ch[CONTROL_CHANNEL_THROTTLE].source = thr;
    cfg->ch[CONTROL_CHANNEL_YAW].source      = yaw;
    cfg->mode = mode;
}

static void BuildDefaults(Cfg *cfg)
{
    for (uint32_t i = 0U; i < CONTROL_CHANNEL_COUNT; i++)
    {
        cfg->ch[i].reversed = 0U;
        cfg->ch[i].trim     = 0;
        cfg->ch[i].minimum  = -1000;
        cfg->ch[i].maximum  = 1000;
        cfg->fs.safe[i]     = 0;
    }

    cfg->ch[CONTROL_CHANNEL_AUX1].source  = INPUT_SRC_POT;
    cfg->ch[CONTROL_CHANNEL_AUX1].minimum = 0;
    cfg->ch[CONTROL_CHANNEL_AUX2].source  = INPUT_SRC_AUX2;   /* pot on PB0 */
    cfg->ch[CONTROL_CHANNEL_AUX2].minimum = 0;
    cfg->fs.safe[CONTROL_CHANNEL_THROTTLE] = -1000;
    cfg->fs.mode = CONTROL_FAILSAFE_STOP_TX;

    SetSourcesForMode(cfg, 2U);
}

static void CommitCfg(const Cfg *newcfg)
{
    RTOS_ENTER_CRITICAL();
    s_cfg = *newcfg;
    s_cfg_version++;
    RTOS_EXIT_CRITICAL();
}

static void CopyCfgLocal(Cfg *dst)
{
    RTOS_ENTER_CRITICAL();
    *dst = s_cfg;
    RTOS_EXIT_CRITICAL();
}

void ControlManager_RestoreDefaults(void)
{
    Cfg c;
    BuildDefaults(&c);
    CommitCfg(&c);
}

void ControlManager_Init(void)
{
    s_state = (Control_State){0};
    s_published = (Control_State){0};
    BuildDefaults(&s_cfg);
    s_cache = s_cfg;
    s_cache_version = s_cfg_version;
}

/* ---------------- configuration API ---------------- */

bool ControlManager_SetChannelConfig(Control_Channel channel,
                                     const Control_ChannelConfig *config)
{
    Cfg c;

    if ((config == 0) ||
        (channel >= CONTROL_CHANNEL_COUNT) ||
        (config->source >= INPUT_SRC_COUNT) ||
        (config->reversed > 1U) ||
        (config->minimum > config->maximum) ||
        (config->minimum < -1000) || (config->maximum > 1000))
    {
        return false;
    }

    CopyCfgLocal(&c);
    c.ch[channel] = *config;
    CommitCfg(&c);
    return true;
}

bool ControlManager_GetChannelConfig(Control_Channel channel,
                                     Control_ChannelConfig *config)
{
    if ((config == 0) || (channel >= CONTROL_CHANNEL_COUNT))
    {
        return false;
    }

    RTOS_ENTER_CRITICAL();
    *config = s_cfg.ch[channel];
    RTOS_EXIT_CRITICAL();
    return true;
}

bool ControlManager_SetMode(uint8_t mode)
{
    Cfg c;

    if ((mode < 1U) || (mode > 4U)) { return false; }

    CopyCfgLocal(&c);
    SetSourcesForMode(&c, mode);
    CommitCfg(&c);
    return true;
}

uint8_t ControlManager_GetMode(void)
{
    return s_cfg.mode;
}

bool ControlManager_AdjustTrim(Control_Channel channel, int16_t delta)
{
    Cfg c;
    int32_t t;

    if (channel >= CONTROL_CHANNEL_COUNT) { return false; }

    CopyCfgLocal(&c);
    t = (int32_t)c.ch[channel].trim + delta;
    if (t > CONTROL_TRIM_LIMIT)  { t = CONTROL_TRIM_LIMIT; }
    if (t < -CONTROL_TRIM_LIMIT) { t = -CONTROL_TRIM_LIMIT; }
    c.ch[channel].trim = (int16_t)t;
    CommitCfg(&c);
    return true;
}

void ControlManager_ResetTrims(void)
{
    Cfg c;
    CopyCfgLocal(&c);
    for (uint32_t i = 0U; i < CONTROL_CHANNEL_COUNT; i++) { c.ch[i].trim = 0; }
    CommitCfg(&c);
}

bool ControlManager_SetFailsafe(const Control_Failsafe *fs)
{
    Cfg c;

    if ((fs == 0) || (fs->mode > CONTROL_FAILSAFE_SAFE_VALUES)) { return false; }

    for (uint32_t i = 0U; i < CONTROL_CHANNEL_COUNT; i++)
    {
        int16_t lo = ((i == CONTROL_CHANNEL_AUX1) || (i == CONTROL_CHANNEL_AUX2)) ? 0 : -1000;
        if ((fs->safe[i] < lo) || (fs->safe[i] > 1000)) { return false; }
    }

    CopyCfgLocal(&c);
    c.fs = *fs;
    CommitCfg(&c);
    return true;
}

void ControlManager_GetFailsafe(Control_Failsafe *fs)
{
    RTOS_ENTER_CRITICAL();
    *fs = s_cfg.fs;
    RTOS_EXIT_CRITICAL();
}

/* ---------------- processing (Control task) ---------------- */

static void RefreshCache(void)
{
    if (s_cfg_version != s_cache_version)
    {
        RTOS_ENTER_CRITICAL();
        s_cache = s_cfg;
        s_cache_version = s_cfg_version;
        RTOS_EXIT_CRITICAL();
    }
}

void ControlManager_Update(const Input_State *input)
{
    Control_State st;

    if (input == 0) { return; }

    RefreshCache();

    st.roll     = ApplyChannelConfig(input, &s_cache.ch[CONTROL_CHANNEL_ROLL]);
    st.pitch    = ApplyChannelConfig(input, &s_cache.ch[CONTROL_CHANNEL_PITCH]);
    st.throttle = ApplyChannelConfig(input, &s_cache.ch[CONTROL_CHANNEL_THROTTLE]);
    st.yaw      = ApplyChannelConfig(input, &s_cache.ch[CONTROL_CHANNEL_YAW]);
    st.aux1     = ApplyChannelConfig(input, &s_cache.ch[CONTROL_CHANNEL_AUX1]);
    st.aux2     = ApplyChannelConfig(input, &s_cache.ch[CONTROL_CHANNEL_AUX2]);
    st.switches = input->switches;                       /* SW1..SW8 */

    s_state = st;

    RTOS_ENTER_CRITICAL();
    s_published = st;
    RTOS_EXIT_CRITICAL();
}

void ControlManager_BuildSafeState(Control_State *out, uint8_t switches)
{
    RefreshCache();

    out->roll     = s_cache.fs.safe[CONTROL_CHANNEL_ROLL];
    out->pitch    = s_cache.fs.safe[CONTROL_CHANNEL_PITCH];
    out->throttle = s_cache.fs.safe[CONTROL_CHANNEL_THROTTLE];
    out->yaw      = s_cache.fs.safe[CONTROL_CHANNEL_YAW];
    out->aux1     = s_cache.fs.safe[CONTROL_CHANNEL_AUX1];
    out->aux2     = s_cache.fs.safe[CONTROL_CHANNEL_AUX2];
    out->switches = switches;
}

const Control_State *ControlManager_GetState(void)
{
    return &s_state;
}

void ControlManager_GetSnapshot(Control_State *out)
{
    RTOS_ENTER_CRITICAL();
    *out = s_published;
    RTOS_EXIT_CRITICAL();
}
