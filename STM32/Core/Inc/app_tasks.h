/*
 * app_tasks.h
 *
 *  Created on: Oct 14, 2026
 *      Author: Balapriyan
 *
 * Task set, shared status and timing instrumentation.
 *
 *  prio  task        trigger                       role
 *  ----  ----------  ----------------------------  -----------------------------
 *   40   Radio       notify (frame / nRF IRQ)      TX state machine, owns SPI1
 *   36   Input       notify (ADC DMA half, 2 ms)   ADC blocks -> input state
 *   35   Control     notify (Input)                mapping/trims -> radio frame
 *   32   Keys        vTaskDelayUntil 1 ms          keypad / buttons / encoder
 *   28   Supervisor  notify or 10 ms               link, faults, recovery, alerts
 *   24   UI          notify or 10 ms               menus + async OLED flush
 *   20   Buzzer      queue (+ segment timeout)     tone patterns
 *   12   Diag        100 ms                        CPU load, stacks, storage
 */
#ifndef APP_TASKS_H
#define APP_TASKS_H

#include <stdint.h>
#include <stdbool.h>
#include "app_config.h"
#include "settings_store.h"

/* Order is also the Diag_RegisterTask order (slot index). */
typedef enum
{
    APP_TASK_RADIO = 0,
    APP_TASK_CONTROL,
    APP_TASK_BUZZER,
    APP_TASK_UI,
    APP_TASK_INPUT,
    APP_TASK_KEYS,
    APP_TASK_SUPERVISOR,
    APP_TASK_DIAG,

    APP_TASK_COUNT
} AppTaskId;

typedef struct
{
    uint32_t runs;
    uint32_t last_exec_us;
    uint32_t max_exec_us;
    uint32_t last_period_us;
    uint32_t min_period_us;
    uint32_t max_period_us;
    uint32_t stack_free_words;
    uint16_t cpu_x10;            /* % * 10 over the last diag window */
} AppTaskStats;

extern volatile AppTaskStats g_app_stats[APP_TASK_COUNT];

typedef enum
{
    APP_ADC_NOT_STARTED = 0,
    APP_ADC_RUNNING,
    APP_ADC_STALLED,
    APP_ADC_FAULT
} AppAdcState;

typedef struct
{
    uint8_t  state;              /* AppAdcState */
    uint32_t half_irqs;
    uint32_t full_irqs;
    uint32_t blocks_processed;
    uint32_t torn_blocks;        /* DMA overwrote a block before we read it */
    uint32_t stalls;
    uint32_t dma_errors;
    uint32_t last_isr_us;
} AppAdcDebug;

extern volatile AppAdcDebug g_app_adc;

/* End-to-end latency instrumentation (all in microseconds). */
typedef struct
{
    uint32_t isr_to_input_last, isr_to_input_max;         /* DMA ISR -> Input task running   */
    uint32_t input_exec_last,   input_exec_max;           /* ADC block processing            */
    uint32_t isr_to_control_last, isr_to_control_max;     /* DMA ISR -> frame published      */
    uint32_t publish_to_tx_last, publish_to_tx_max;       /* frame published -> CE pulse done*/
    uint32_t sample_to_tx_last,  sample_to_tx_max;        /* last ADC scan -> CE pulse done  */
    uint32_t sample_to_tx_min;
    uint32_t irq_to_radio_last,  irq_to_radio_max;        /* nRF IRQ edge -> Radio task runs */
    uint32_t tx_period_last, tx_period_min, tx_period_max;/* TX start to TX start            */
    uint32_t frames_published;
    uint32_t frames_sent;
    uint32_t frames_superseded;  /* newer frame replaced an unsent one      */
    uint32_t tx_late_periods;    /* TX period > 1.5 * nominal               */
    uint32_t sample_to_tx_over_budget;   /* frames with sample->CE >= APP_LATENCY_BUDGET_US (2 ms): must stay 0 */
    uint32_t sample_to_tx_over_target;   /* v3: frames with sample->CE > APP_LATENCY_TARGET_US (1.8 ms): engineering target */
    uint32_t sample_to_tx_hist[APP_LATENCY_HIST_BINS]; /* v3: sample->CE histogram, bin = APP_LATENCY_HIST_BIN_US wide, last bin = overflow.
                                                        * p95/p99/p99.9 are read from it in the debugger (see RC_LATENCY_ANALYSIS_V3.md) */
    uint32_t frames_waited_for_radio;    /* a fresh frame was ready while the radio still retried an old one   */
} AppLatencyStats;

extern volatile AppLatencyStats g_app_latency;

/* UI-facing warnings */
#define APP_WARN_LOW_BATTERY    (1UL << 0)
#define APP_WARN_LINK_LOST      (1UL << 1)
#define APP_WARN_INPUT_INVALID  (1UL << 2)
#define APP_WARN_FAILSAFE       (1UL << 3)
#define APP_WARN_RADIO_FAULT    (1UL << 4)
#define APP_WARN_DISPLAY_FAULT  (1UL << 5)
#define APP_WARN_STORAGE        (1UL << 6)

typedef struct
{
    bool     link_up;
    bool     link_ever_up;
    uint32_t last_ack_age_ms;
    uint8_t  link_quality_pct;
    bool     radio_ok;
    bool     radio_recovering;
    uint32_t radio_recoveries;
    bool     adc_ok;
    bool     battery_enabled;
    bool     battery_valid;
    bool     battery_low;
    uint16_t battery_mV;
    uint8_t  battery_pct;
    bool     arm_enabled;
    bool     armed;
    uint32_t warnings;
    uint8_t  cpu_load_pct;
    uint8_t  store_state;        /* Store_Result of the last commit */
    bool     store_dirty;
    bool     store_needs_erase;
} AppStatus;

/* ---- life cycle ---- */
bool AppTasks_Start(void);                      /* before osKernelStart() */
void AppTasks_Fatal(AppFatalCode code);         /* never returns          */

/* ---- status (thread safe) ---- */
void AppTasks_GetStatus(AppStatus *out);
bool AppTasks_AdcHealthy(void);

/* ---- operating-mode radio gate (Bluetooth HID mode) ----
 * AppTasks_RadioHold(true) asks the Radio task to finish the packet in flight, power the
 * nRF24 down and stay parked; AppTasks_RadioHold(false) re-initialises it with the unchanged
 * RadioManager_Config. Non-blocking; the Radio task does the work. Progress is visible
 * through AppTasks_RadioModeState(). Used only by the Bluetooth task. */
typedef enum
{
    APP_RADIO_MODE_RUNNING = 0,
    APP_RADIO_MODE_PARKED,
    APP_RADIO_MODE_RESTORING
} AppRadioModeState;

void    AppTasks_RadioHold(bool hold);
uint8_t AppTasks_RadioModeState(void);
uint32_t AppTasks_RadioRestoreFailures(void);   /* RadioManager_Init() failures while restoring (retried with back-off) */

/* ---- configuration (thread safe, any task) ---- */
void AppTasks_SetLinkTimeout(uint16_t ms);
void AppTasks_SetBattery(bool enabled, uint16_t warn_mv);
void AppTasks_SetArmSwitch(uint8_t arm_switch_1_to_8_or_0);

/* ---- storage (executed by the Diag task) ---- */
void AppTasks_RequestSave(bool allow_erase);    /* non-blocking request   */
void AppTasks_ClearStoreResult(void);


#endif /* APP_TASKS_H */
