/*
 * diag.h - time base, error log and scheduler run-time accounting
 */
#ifndef DIAG_H
#define DIAG_H

#include <stdint.h>
#include <stdbool.h>
#include "stm32f4xx.h"

/* Free-running 1 MHz 32-bit timestamp (TIM2). Wraps every ~71.6 min. */
static inline uint32_t Diag_Now_us(void)
{
    return TIM2->CNT;
}

/* DWT cycle counter helpers (enabled in main.c) */
static inline uint32_t Diag_Cycles(void)
{
    return DWT->CYCCNT;
}

typedef enum
{
    DIAG_ERR_NONE = 0,
    DIAG_ERR_ADC_STALL,
    DIAG_ERR_ADC_TORN,
    DIAG_ERR_RADIO_SPI,
    DIAG_ERR_RADIO_RECOVERY,
    DIAG_ERR_RADIO_TIMEOUT,
    DIAG_ERR_DISPLAY_I2C,
    DIAG_ERR_DISPLAY_RECOVERY,
    DIAG_ERR_UI_QUEUE_FULL,
    DIAG_ERR_STORE_FAIL,
    DIAG_ERR_DEADLINE_RADIO,
    DIAG_ERR_BUZZER_QUEUE_FULL
} Diag_ErrorCode;

#define DIAG_ERR_LOG_SIZE 8U

typedef struct
{
    uint32_t count[16];                        /* per code           */
    uint8_t  last_code[DIAG_ERR_LOG_SIZE];     /* ring, newest last  */
    uint32_t last_ms[DIAG_ERR_LOG_SIZE];
    uint8_t  head;
    uint32_t total;
} Diag_ErrorLog;

extern volatile Diag_ErrorLog g_diag_errors;

/* Safe from any task or ISR (no RTOS calls, tiny). */
void Diag_LogError(Diag_ErrorCode code, uint32_t now_ms);

/* ---- run-time accounting via FreeRTOS trace hooks ---- */
#define DIAG_MAX_TRACKED 12U

typedef struct
{
    void    *tcb;
    uint32_t cycles_total;   /* accumulated CPU cycles          */
    uint32_t cycles_window;  /* since last Diag_RunStatsWindow  */
} Diag_TaskSlot;

void Diag_RunStatsInit(void);
void Diag_RegisterTask(void *task_handle);

/* Called by traceTASK_SWITCHED_IN/OUT (see FreeRTOSConfig.h). */
void Diag_TraceSwitchedIn(void *tcb);
void Diag_TraceSwitchedOut(void);

/* Close a measurement window: returns CPU load 0..100 (idle excluded)
 * and fills per-slot percentages (x10, i.e. 0..1000). */
uint8_t Diag_RunStatsWindow(uint16_t pct_x10_out[DIAG_MAX_TRACKED],
                            uint8_t *slots_used);

#endif /* DIAG_H */
