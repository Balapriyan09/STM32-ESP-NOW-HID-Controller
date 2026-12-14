/*
 * input_processor.c
 *
 *  Created on: Oct 8, 2026
 *      Author: Balapriyan
 *
 * Executed by the Input task only (writer). Readers use
 * InputProcessor_GetSnapshot(), a <1 us critical-section copy.
 */
#include "input_processor.h"
#include "app_config.h"
#include "board_config.h"
#include "button_actions.h"
#include "rtos_glue.h"

#define N_CH   INPUT_ADC_CHANNEL_COUNT
#define FP     4          /* filter fixed-point fraction bits */

static Input_State       s_state;        /* published */
static Input_Calibration s_cal;
static uint16_t          s_batt_cal = 1000U;
static uint8_t           s_switches;

/* Filter state (writer-private), value << FP */
static int32_t s_flt[N_CH];
static bool    s_flt_primed;
static uint32_t s_batt_slow;             /* << 8 */
static bool    s_batt_primed;

static int16_t Clamp16(int32_t v, int16_t lo, int16_t hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return (int16_t)v;
}

void InputProcessor_SetDefaultCalibration(Input_Calibration *cal)
{
    for (uint32_t i = 0U; i < INPUT_CAL_AXES; i++)
    {
        cal->axis[i].min    = 0U;
        cal->axis[i].center = (i < 4U) ? INPUT_JOYSTICK_CENTER : 0U;
        cal->axis[i].max    = INPUT_ADC_MAX_VALUE;
    }
    cal->deadzone = INPUT_JOYSTICK_DEADZONE;
}

void InputProcessor_Init(void)
{
    s_state = (Input_State){0};
    InputProcessor_SetDefaultCalibration(&s_cal);
    s_batt_cal    = 1000U;
    s_switches    = 0U;
    s_flt_primed  = false;
    s_batt_primed = false;
    for (uint32_t i = 0U; i < N_CH; i++) { s_flt[i] = 0; }
}

bool InputProcessor_SetCalibration(const Input_Calibration *cal)
{
    if (cal == 0) { return false; }

    for (uint32_t i = 0U; i < INPUT_CAL_AXES; i++)
    {
        const Input_AxisCal *a = &cal->axis[i];

        if ((a->max > INPUT_ADC_MAX_VALUE) || (a->min >= a->max))
        {
            return false;
        }
        if ((i < 4U) && ((a->center <= a->min) || (a->center >= a->max)))
        {
            return false;
        }
    }
    if (cal->deadzone > 400U) { return false; }

    RTOS_ENTER_CRITICAL();
    s_cal = *cal;
    RTOS_EXIT_CRITICAL();
    return true;
}

void InputProcessor_GetCalibration(Input_Calibration *cal)
{
    RTOS_ENTER_CRITICAL();
    *cal = s_cal;
    RTOS_EXIT_CRITICAL();
}

void InputProcessor_SetBatteryCal(uint16_t cal_permille)
{
    if ((cal_permille >= 500U) && (cal_permille <= 2000U))
    {
        s_batt_cal = cal_permille;
    }
}

/* ---------------- pure normalisation ---------------- */

int16_t InputProcessor_NormalizeStick(uint16_t raw,
                                      const Input_AxisCal *cal,
                                      uint16_t deadzone)
{
    int32_t centered;
    int32_t span;

    if (raw > INPUT_ADC_MAX_VALUE) { raw = INPUT_ADC_MAX_VALUE; }

    centered = (int32_t)raw - (int32_t)cal->center;

    if ((centered >= -(int32_t)deadzone) && (centered <= (int32_t)deadzone))
    {
        return 0;
    }

    if (centered < 0)
    {
        span = (int32_t)cal->center - (int32_t)cal->min;
        if (span < 1) { span = 1; }
    }
    else
    {
        span = (int32_t)cal->max - (int32_t)cal->center;
        if (span < 1) { span = 1; }
    }

    return Clamp16((centered * 1000) / span, -1000, 1000);
}

uint16_t InputProcessor_NormalizePot(uint16_t raw, const Input_AxisCal *cal)
{
    int32_t span = (int32_t)cal->max - (int32_t)cal->min;
    int32_t v;

    if (span < 1) { span = 1; }
    if (raw > INPUT_ADC_MAX_VALUE) { raw = INPUT_ADC_MAX_VALUE; }

    v = (((int32_t)raw - (int32_t)cal->min) * (int32_t)INPUT_ADC_MAX_VALUE) / span;
    if (v < 0) { v = 0; }
    if (v > (int32_t)INPUT_ADC_MAX_VALUE) { v = (int32_t)INPUT_ADC_MAX_VALUE; }
    return (uint16_t)v;
}

uint16_t InputProcessor_BatteryMilliVolts(uint32_t raw_x16,
                                          uint16_t cal_permille)
{
    /* raw_x16 = ADC * 16 (filtered). mV = raw/4095*VDDA*NUM/DEN*cal */
    uint64_t mv = (uint64_t)raw_x16 * BOARD_VDDA_MV * BOARD_BATT_DIV_NUM;
    mv = mv / ((uint64_t)16U * INPUT_ADC_MAX_VALUE * BOARD_BATT_DIV_DEN);
    mv = (mv * cal_permille) / 1000U;
    return (uint16_t)((mv > 65535ULL) ? 65535U : (uint16_t)mv);
}

/* Legacy API: identical numerical behaviour to the original. */
int16_t InputProcessor_ProcessJoystick(uint16_t adc_value)
{
    Input_AxisCal def = { 0U, INPUT_JOYSTICK_CENTER, INPUT_ADC_MAX_VALUE };
    return InputProcessor_NormalizeStick(adc_value, &def,
                                         INPUT_JOYSTICK_DEADZONE);
}

uint16_t InputProcessor_ProcessPot(uint16_t adc_value)
{
    return (adc_value > INPUT_ADC_MAX_VALUE) ? (uint16_t)INPUT_ADC_MAX_VALUE
                                             : adc_value;
}

/* ---------------- filtering ---------------- */

static uint16_t FilterChannel(uint32_t ch, int32_t avg_fp)
{
    int32_t delta;

    if (!s_flt_primed)
    {
        s_flt[ch] = avg_fp;
    }
    else
    {
        delta = avg_fp - s_flt[ch];
        if ((delta > (APP_ADC_SNAP_COUNTS << FP)) ||
            (delta < -(APP_ADC_SNAP_COUNTS << FP)))
        {
            s_flt[ch] = avg_fp;               /* real movement: no lag */
        }
        else
        {
            s_flt[ch] += delta / (1 << APP_ADC_IIR_SHIFT);   /* noise */
        }
    }

    {
        int32_t v = (s_flt[ch] + (1 << (FP - 1))) >> FP;
        if (v < 0) { v = 0; }
        if (v > (int32_t)INPUT_ADC_MAX_VALUE) { v = (int32_t)INPUT_ADC_MAX_VALUE; }
        return (uint16_t)v;
    }
}

void InputProcessor_ProcessScans(const volatile uint16_t *scans,
                                 uint32_t scan_count)
{
    Input_State st;
    Input_Calibration cal;
    uint32_t navg = APP_ADC_AVG_SCANS;
    uint32_t first;
    uint16_t raw[N_CH];

    if ((scans == 0) || (scan_count == 0U)) { return; }
    if (navg > scan_count) { navg = scan_count; }
    first = scan_count - navg;

    for (uint32_t ch = 0U; ch < N_CH; ch++)
    {
        uint32_t sum = 0U;

        for (uint32_t s = first; s < scan_count; s++)
        {
            sum += scans[(s * N_CH) + ch];
        }
        raw[ch] = FilterChannel(ch, (int32_t)((sum << FP) / navg));
    }

    /* Battery: separate slow filter, input = latest averaged raw. */
    {
        uint32_t x = ((uint32_t)raw[INPUT_ADC_BATT]) << 8;
        if (!s_batt_primed) { s_batt_slow = x; s_batt_primed = true; }
        else { s_batt_slow += ((int32_t)(x - s_batt_slow)) / 256; }
    }
    s_flt_primed = true;

    RTOS_ENTER_CRITICAL();
    cal = s_cal;
    RTOS_EXIT_CRITICAL();

    st.joy1_x_raw = raw[INPUT_ADC_JOY1_X];
    st.joy1_y_raw = raw[INPUT_ADC_JOY1_Y];
    st.joy2_x_raw = raw[INPUT_ADC_JOY2_X];
    st.joy2_y_raw = raw[INPUT_ADC_JOY2_Y];
    st.pot_raw    = raw[INPUT_ADC_POT];
    st.aux2_raw   = raw[INPUT_ADC_AUX2];
    st.batt_raw   = raw[INPUT_ADC_BATT];

    st.joy1_x = InputProcessor_NormalizeStick(st.joy1_x_raw, &cal.axis[0], cal.deadzone);
    st.joy1_y = InputProcessor_NormalizeStick(st.joy1_y_raw, &cal.axis[1], cal.deadzone);
    st.joy2_x = InputProcessor_NormalizeStick(st.joy2_x_raw, &cal.axis[2], cal.deadzone);
    st.joy2_y = InputProcessor_NormalizeStick(st.joy2_y_raw, &cal.axis[3], cal.deadzone);
    st.pot    = InputProcessor_NormalizePot(st.pot_raw,  &cal.axis[4]);
    st.aux2   = InputProcessor_NormalizePot(st.aux2_raw, &cal.axis[5]);
    st.batt_mV = InputProcessor_BatteryMilliVolts(s_batt_slow >> 4, s_batt_cal);

    st.switches = s_switches;
    st.scan_seq = s_state.scan_seq + 1U;

    RTOS_ENTER_CRITICAL();
    s_state = st;
    RTOS_EXIT_CRITICAL();
}

void InputProcessor_ProcessADC(const volatile uint16_t *adc_values)
{
    InputProcessor_ProcessScans(adc_values, 1U);
}

void InputProcessor_SetSwitches(uint8_t bits)
{
    s_switches = bits;
}

void InputProcessor_ProcessSwitches(void)
{
    s_switches = ButtonActions_GetSwitchBits();
}

void InputProcessor_GetSnapshot(Input_State *out)
{
    RTOS_ENTER_CRITICAL();
    *out = s_state;
    RTOS_EXIT_CRITICAL();
}

const Input_State *InputProcessor_GetState(void)
{
    return &s_state;
}

bool InputProcessor_GetSwitch(uint8_t switch_number)
{
    if ((switch_number < 1U) || (switch_number > INPUT_SWITCH_COUNT))
    {
        return false;
    }
    return (s_state.switches & (1U << (switch_number - 1U))) != 0U;
}

uint8_t InputProcessor_GetSwitches(void)
{
    return s_state.switches;
}
