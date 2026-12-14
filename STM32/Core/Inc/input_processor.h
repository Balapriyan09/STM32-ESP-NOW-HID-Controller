/*
 * input_processor.h
 *
 *  Created on: Oct 8, 2026
 *      Author: Balapriyan
 *  Updated: 7-channel DMA ADC, calibration, filtering, battery.
 */
#ifndef INPUT_PROCESSOR_H
#define INPUT_PROCESSOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/* ADC channels in DMA rank order (== board_pins.h) */
#define INPUT_ADC_CHANNEL_COUNT      7U
#define INPUT_ADC_MAX_VALUE          4095U
#define INPUT_JOYSTICK_CENTER        2048U
#define INPUT_JOYSTICK_DEADZONE      80U
#define INPUT_SWITCH_COUNT           8U   /* SW1..SW8 (keypad functions + PC14/PC15 switches) */

typedef enum
{
    INPUT_ADC_JOY1_X = 0,   /* PA0 ADC1 */
    INPUT_ADC_JOY1_Y,       /* PA1 ADC2 */
    INPUT_ADC_JOY2_X,       /* PA2 ADC3 */
    INPUT_ADC_JOY2_Y,       /* PA3 ADC4 */
    INPUT_ADC_POT,          /* PA4 ADC5 */
    INPUT_ADC_AUX2,         /* PB0 ADC6 */
    INPUT_ADC_BATT          /* PB1 ADC7 */
} Input_ADC_Channel;

/* Calibrated axes: the 4 sticks + 2 pots (battery is not calibrated here) */
#define INPUT_CAL_AXES               6U

typedef struct
{
    uint16_t min;
    uint16_t center;
    uint16_t max;
} Input_AxisCal;

typedef struct
{
    Input_AxisCal axis[INPUT_CAL_AXES];
    uint16_t      deadzone;            /* counts, sticks only */
} Input_Calibration;

typedef struct
{
    /* Raw (averaged + filtered) ADC values 0..4095 */
    uint16_t joy1_x_raw;
    uint16_t joy1_y_raw;
    uint16_t joy2_x_raw;
    uint16_t joy2_y_raw;
    uint16_t pot_raw;
    uint16_t aux2_raw;
    uint16_t batt_raw;

    /* Processed joysticks -1000..+1000 */
    int16_t joy1_x;
    int16_t joy1_y;
    int16_t joy2_x;
    int16_t joy2_y;

    uint16_t pot;      /* 0..4095 (calibrated) */
    uint16_t aux2;     /* 0..4095 (calibrated) */

    uint16_t batt_mV;  /* slow-filtered battery voltage */

    uint8_t  switches; /* packed switch bits (bit0..7)  */
    uint32_t scan_seq; /* number of processed ADC blocks */
} Input_State;

void InputProcessor_Init(void);

/* Calibration (thread safe) */
void InputProcessor_SetDefaultCalibration(Input_Calibration *cal);
bool InputProcessor_SetCalibration(const Input_Calibration *cal);
void InputProcessor_GetCalibration(Input_Calibration *cal);
/* Battery scale: permille correction, 1000 = nominal divider */
void InputProcessor_SetBatteryCal(uint16_t cal_permille);

/*
 * Process one DMA half-buffer: scan_count scans of 7 samples each
 * (scan-major). The latest APP_ADC_AVG_SCANS scans are averaged, then
 * filtered, normalised and published atomically.
 */
void InputProcessor_ProcessScans(const volatile uint16_t *scans,
                                 uint32_t scan_count);

/* Single-scan convenience wrapper (legacy API). */
void InputProcessor_ProcessADC(const volatile uint16_t *adc_values);

/* Pull the packed switch bits from ButtonActions. */
void InputProcessor_ProcessSwitches(void);
void InputProcessor_SetSwitches(uint8_t bits);

/* Thread-safe copy of the published state. */
void InputProcessor_GetSnapshot(Input_State *out);

/* Pointer API kept for single-context use only (diagnostics). */
const Input_State *InputProcessor_GetState(void);

/* Legacy normalisation (default calibration, default deadzone). */
int16_t  InputProcessor_ProcessJoystick(uint16_t adc_value);
uint16_t InputProcessor_ProcessPot(uint16_t adc_value);

/* Calibrated normalisation (pure functions). */
int16_t  InputProcessor_NormalizeStick(uint16_t raw,
                                       const Input_AxisCal *cal,
                                       uint16_t deadzone);
uint16_t InputProcessor_NormalizePot(uint16_t raw, const Input_AxisCal *cal);
uint16_t InputProcessor_BatteryMilliVolts(uint32_t raw_x16,
                                          uint16_t cal_permille);

bool    InputProcessor_GetSwitch(uint8_t switch_number);
uint8_t InputProcessor_GetSwitches(void);

#ifdef __cplusplus
}
#endif

#endif /* INPUT_PROCESSOR_H */
