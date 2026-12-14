/*
 * app_tasks.c
 *
 *  Created on: Oct 14, 2026
 *      Author: Balapriyan
 *
 * Data flow (all hand-offs are task notifications, no polling):
 *
 *  TIM3 TRGO 4 kHz -> ADC scan -> DMA circular (2 halves x 8 scans)
 *      half/complete IRQ (every 2 ms, hardware timed)
 *        -> Input task   : copy block, verify not torn, average/filter
 *        -> Control task : mapping, trims, endpoints -> frame mailbox
 *        -> Radio task   : encode, SPI payload, CE pulse
 *      nRF24 IRQ (EXTI10) -> Radio task : status, retries, next frame
 *
 * Every shared object is either single-writer with a <1 us critical
 * section copy, or a lock-free aligned 32-bit word. No mutexes.
 */
#include "app_tasks.h"
#include "main.h"
#include "board_config.h"
#include "diag.h"
#include "watchdog.h"
#include "pin_debug.h"
#include "pin_probe.h"
#include "board_inputs.h"
#include "rtos_glue.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "input_processor.h"
#include "control_manager.h"
#include "rc_protocol.h"
#include "radio_manager.h"
#include "nrf24.h"
#include "matrix_scanner.h"
#include "gpio_buttons.h"
#include "rotary_encoder.h"
#include "button_actions.h"
#include "buzzer_manager.h"
#include "sh1106.h"
#include "ui_manager.h"
#include "ui_cmd.h"
#include "settings_store.h"
#include "settings_apply.h"

#include <string.h>

/* ------------------------------------------------------------------ */
/* constants / events                                                  */
/* ------------------------------------------------------------------ */

#define HALF_WORDS   (APP_ADC_SCANS_PER_HALF * INPUT_ADC_CHANNEL_COUNT)
#define TOTAL_WORDS  (2U * HALF_WORDS)

#define EVT_RADIO_FRAME    (1UL << 0)
#define EVT_RADIO_IRQ      (1UL << 1)
#define EVT_RADIO_SUSPEND  (1UL << 2)
#define EVT_RADIO_RESUME   (1UL << 3)

#define EVT_SUP_ACK        (1UL << 0)
#define EVT_SUP_WAKE       (1UL << 1)

#define EVT_IN_ADC         (1UL << 0)
#define EVT_CTL_INPUT      (1UL << 0)
#define EVT_UI_CMD         (1UL << 0)
#define EVT_UI_DISPLAY     (1UL << 1)
#define EVT_DIAG_WAKE      (1UL << 0)

#define UI_QUEUE_LEN       16U

volatile AppTaskStats   g_app_stats[APP_TASK_COUNT];
volatile AppAdcDebug    g_app_adc;
volatile AppLatencyStats g_app_latency;

volatile uint32_t g_fatal_code;

/* ------------------------------------------------------------------ */
/* static RTOS objects                                                 */
/* ------------------------------------------------------------------ */

static TaskHandle_t s_h[APP_TASK_COUNT];
static StaticTask_t s_tcb[APP_TASK_COUNT];

static StackType_t s_stk_radio[APP_STACK_RADIO_WORDS];
static StackType_t s_stk_control[APP_STACK_CONTROL_WORDS];
static StackType_t s_stk_buzzer[APP_STACK_BUZZER_WORDS];
static StackType_t s_stk_ui[APP_STACK_UI_WORDS];
static StackType_t s_stk_input[APP_STACK_INPUT_WORDS];
static StackType_t s_stk_keys[APP_STACK_KEYS_WORDS];
static StackType_t s_stk_sup[APP_STACK_SUPERVISOR_WORDS];
static StackType_t s_stk_diag[APP_STACK_DIAG_WORDS];

static StaticQueue_t s_ui_q_cb;
static uint8_t       s_ui_q_buf[UI_QUEUE_LEN * sizeof(UiCmd)];
static QueueHandle_t s_ui_q;

/* ------------------------------------------------------------------ */
/* shared state                                                        */
/* ------------------------------------------------------------------ */

typedef struct
{
    Control_State c;
    uint32_t      seq;          /* increments per publish          */
    uint32_t      sample_us;    /* ADC DMA ISR timestamp           */
    uint32_t      publish_us;
    uint8_t       safe;         /* safe-values frame               */
} AppFrame;

static AppFrame s_frame;
static uint32_t s_frame_seq;

static volatile uint16_t s_adc_dma[TOTAL_WORDS] __attribute__((aligned(4)));
static volatile uint8_t  s_adc_half_ready;
static volatile uint32_t s_adc_isr_us;
static volatile uint8_t  s_adc_state;
static volatile uint8_t  s_adc_restart;

static volatile uint32_t s_in_isr_us;     /* sample timestamp for Control   */
static volatile uint32_t s_last_ack_us;
static volatile bool     s_ever_acked;
static volatile uint32_t s_radio_fault_events;
static volatile bool     s_radio_suspended;
static volatile bool     s_tx_paused;
static volatile uint16_t s_link_timeout_ms = APP_LINK_LOSS_TIMEOUT_MS;
static volatile bool     s_batt_enabled = true;
static volatile uint16_t s_batt_warn_mv = APP_BATT_WARN_MV_DEFAULT;
static volatile uint8_t  s_arm_switch;
static volatile uint8_t  s_save_req;      /* 0 none, 1 normal, 2 allow erase */
static volatile uint8_t  s_store_state = STORE_NOTHING;
static volatile uint8_t  s_cpu_load;
static volatile uint32_t s_radio_recoveries;
static volatile bool     s_radio_recovering;
static volatile uint8_t  s_mode_hold = 1U; /* operating mode: 1 = nRF24 must stay parked. Starts at 1 = POWER-UP INTERLOCK:
                                            * the Bluetooth task releases it after the ESP32 has been interrogated
                                            * (BOOT_SYNC, <= OM_BOOT_SYNC_MS), so an STM32 reset can never overlap a BLE
                                            * session that the ESP32 kept running. Set before the scheduler starts. */
static volatile uint8_t  s_mode_state;    /* AppRadioModeState, written by the Radio task only           */
static volatile uint32_t s_restore_fail;  /* RadioManager_Init() failures while restoring after a hold    */

static AppStatus s_status;

/* ------------------------------------------------------------------ */
/* timing helpers                                                      */
/* ------------------------------------------------------------------ */

static uint32_t s_tm_t0[APP_TASK_COUNT];
static uint32_t s_tm_last[APP_TASK_COUNT];
static bool     s_tm_have[APP_TASK_COUNT];

static void TmBegin(AppTaskId id)
{
    uint32_t now = Diag_Now_us();
    volatile AppTaskStats *s = &g_app_stats[id];

    if (s_tm_have[id])
    {
        uint32_t p = (uint32_t)(now - s_tm_last[id]);
        s->last_period_us = p;
        if (p < s->min_period_us) { s->min_period_us = p; }
        if (p > s->max_period_us) { s->max_period_us = p; }
    }
    s_tm_have[id] = true;
    s_tm_last[id] = now;
    s_tm_t0[id]   = now;
}

static void TmEnd(AppTaskId id)
{
    uint32_t e = (uint32_t)(Diag_Now_us() - s_tm_t0[id]);
    volatile AppTaskStats *s = &g_app_stats[id];

    s->last_exec_us = e;
    if (e > s->max_exec_us) { s->max_exec_us = e; }
    s->runs++;
}

static inline void Max32(volatile uint32_t *dst, uint32_t v)
{
    if (v > *dst) { *dst = v; }
}

/* ------------------------------------------------------------------ */
/* ISR glue                                                            */
/* ------------------------------------------------------------------ */

static void AdcIsr(uint8_t half)
{
    BaseType_t woken = pdFALSE;

    s_adc_isr_us = Diag_Now_us();
    s_adc_half_ready = half;
    if (half == 0U) { g_app_adc.half_irqs++; } else { g_app_adc.full_irqs++; }

    if (s_h[APP_TASK_INPUT] != NULL)
    {
        (void)xTaskNotifyFromISR(s_h[APP_TASK_INPUT], EVT_IN_ADC, eSetBits, &woken);
    }
    portYIELD_FROM_ISR(woken);
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc == &hadc1) { AdcIsr(0U); }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc == &hadc1) { AdcIsr(1U); }
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc == &hadc1)
    {
        g_app_adc.dma_errors++;
        s_adc_restart = 1U;
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == NRF24_IRQ_Pin)
    {
        BaseType_t woken = pdFALSE;

        RadioManager_OnIrq(Diag_Now_us());
        if (s_h[APP_TASK_RADIO] != NULL)
        {
            (void)xTaskNotifyFromISR(s_h[APP_TASK_RADIO], EVT_RADIO_IRQ,
                                     eSetBits, &woken);
        }
        portYIELD_FROM_ISR(woken);
    }
}

static void DisplayNotifyFromIsr(void)
{
    BaseType_t woken = pdFALSE;

    if (s_h[APP_TASK_UI] != NULL)
    {
        (void)xTaskNotifyFromISR(s_h[APP_TASK_UI], EVT_UI_DISPLAY, eSetBits, &woken);
    }
    portYIELD_FROM_ISR(woken);
}

/* ------------------------------------------------------------------ */
/* frame mailbox                                                       */
/* ------------------------------------------------------------------ */

static void FramePublish(const Control_State *c, uint32_t sample_us, bool safe)
{
    AppFrame f;

    f.c = *c;
    f.sample_us = sample_us;
    f.publish_us = Diag_Now_us();
    f.safe = safe ? 1U : 0U;

    RTOS_ENTER_CRITICAL();
    f.seq = ++s_frame_seq;
    s_frame = f;
    RTOS_EXIT_CRITICAL();

    g_app_latency.frames_published++;
    (void)xTaskNotify(s_h[APP_TASK_RADIO], EVT_RADIO_FRAME, eSetBits);
}

static void FrameRead(AppFrame *out)
{
    RTOS_ENTER_CRITICAL();
    *out = s_frame;
    RTOS_EXIT_CRITICAL();
}

/* ------------------------------------------------------------------ */
/* INPUT task: ADC DMA block -> filtered input state                   */
/* ------------------------------------------------------------------ */

static bool AdcStart(void)
{
    (void)memset((void *)s_adc_dma, 0, sizeof(s_adc_dma));

    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_adc_dma, TOTAL_WORDS) != HAL_OK)
    {
        return false;
    }
    return (HAL_TIM_Base_Start(&htim3) == HAL_OK);
}

static bool DmaBlockIntact(uint8_t half)
{
    /* NDTR counts down from TOTAL_WORDS: position = words written so far */
    uint32_t pos = TOTAL_WORDS - __HAL_DMA_GET_COUNTER(&hdma_adc1);
    if (pos >= TOTAL_WORDS) { pos = 0U; }
    return (half == 0U) ? (pos >= HALF_WORDS) : (pos < HALF_WORDS);
}

static void InputTask(void *arg)
{
    uint16_t local[HALF_WORDS];
    uint32_t timeouts = 0U;

    (void)arg;

    s_adc_state = (uint8_t)APP_ADC_NOT_STARTED;
    g_app_adc.state = s_adc_state;

    if (!AdcStart())
    {
        s_adc_state = (uint8_t)APP_ADC_FAULT;
        g_app_adc.state = s_adc_state;
        Diag_LogError(DIAG_ERR_ADC_STALL, xTaskGetTickCount());
    }

    for (;;)
    {
        uint32_t bits = 0U;
        uint8_t half;
        uint32_t isr_us;
        uint32_t t0;

        if (xTaskNotifyWait(0U, 0xFFFFFFFFUL, &bits,
                            pdMS_TO_TICKS(APP_INPUT_WAIT_MS)) != pdTRUE)
        {
            timeouts++;
            if ((timeouts >= APP_ADC_STALL_CYCLES) &&
                (s_adc_state != (uint8_t)APP_ADC_STALLED))
            {
                s_adc_state = (uint8_t)APP_ADC_STALLED;
                g_app_adc.state = s_adc_state;
                g_app_adc.stalls++;
                Diag_LogError(DIAG_ERR_ADC_STALL, xTaskGetTickCount());
                (void)xTaskNotify(s_h[APP_TASK_CONTROL], EVT_CTL_INPUT, eSetBits);
            }
            if ((timeouts % 20U) == 0U) { s_adc_restart = 1U; }
        }

        if (s_adc_restart != 0U)
        {
            s_adc_restart = 0U;
            (void)HAL_TIM_Base_Stop(&htim3);
            (void)HAL_ADC_Stop_DMA(&hadc1);
            if (!AdcStart()) { s_adc_state = (uint8_t)APP_ADC_FAULT; }
            g_app_adc.state = s_adc_state;
        }

        if ((bits & EVT_IN_ADC) == 0U) { continue; }

        TmBegin(APP_TASK_INPUT);
        t0 = Diag_Now_us();
        half = s_adc_half_ready;
        isr_us = s_adc_isr_us;

        g_app_latency.isr_to_input_last = (uint32_t)(t0 - isr_us);
        Max32(&g_app_latency.isr_to_input_max, g_app_latency.isr_to_input_last);

        if (DmaBlockIntact(half))
        {
            (void)memcpy(local, (const void *)&s_adc_dma[half * HALF_WORDS], sizeof(local));

            if (DmaBlockIntact(half))      /* still intact after the copy */
            {
                InputProcessor_ProcessSwitches();
                InputProcessor_ProcessScans(local, APP_ADC_SCANS_PER_HALF);

                timeouts = 0U;
                g_app_adc.blocks_processed++;
                g_app_adc.last_isr_us = isr_us;
                s_adc_state = (uint8_t)APP_ADC_RUNNING;
                g_app_adc.state = s_adc_state;
                s_in_isr_us = isr_us;

                (void)xTaskNotify(s_h[APP_TASK_CONTROL], EVT_CTL_INPUT, eSetBits);
            }
            else
            {
                g_app_adc.torn_blocks++;
                Diag_LogError(DIAG_ERR_ADC_TORN, xTaskGetTickCount());
            }
        }
        else
        {
            g_app_adc.torn_blocks++;
            Diag_LogError(DIAG_ERR_ADC_TORN, xTaskGetTickCount());
        }

        g_app_latency.input_exec_last = (uint32_t)(Diag_Now_us() - t0);
        Max32(&g_app_latency.input_exec_max, g_app_latency.input_exec_last);
        TmEnd(APP_TASK_INPUT);
    }
}

/* ------------------------------------------------------------------ */
/* CONTROL task: input state -> channel values -> frame                */
/* ------------------------------------------------------------------ */

static void ControlTask(void *arg)
{
    Input_State in;
    Control_State safe;
    Control_Failsafe fs;

    (void)arg;

    for (;;)
    {
        uint32_t bits = 0U;
        bool got = (xTaskNotifyWait(0U, 0xFFFFFFFFUL, &bits,
                                    pdMS_TO_TICKS(APP_CONTROL_WAIT_MS)) == pdTRUE);

        TmBegin(APP_TASK_CONTROL);

        if (got && (s_adc_state == (uint8_t)APP_ADC_RUNNING))
        {
            uint32_t sample_us = s_in_isr_us;

            InputProcessor_GetSnapshot(&in);
            ControlManager_Update(&in);

            FramePublish(ControlManager_GetState(), sample_us, false);

            {
                uint32_t d = (uint32_t)(Diag_Now_us() - sample_us);
                g_app_latency.isr_to_control_last = d;
                Max32(&g_app_latency.isr_to_control_max, d);
            }
        }
        else
        {
            /* Inputs are not valid (ADC stalled / fault). Policy:
             *  STOP_TX     -> stay silent, the receiver's own failsafe acts
             *  SAFE_VALUES -> keep sending configured safe values */
            ControlManager_GetFailsafe(&fs);
            if (fs.mode == (uint8_t)CONTROL_FAILSAFE_SAFE_VALUES)
            {
                ControlManager_BuildSafeState(&safe, ButtonActions_GetSwitchBits());
                FramePublish(&safe, Diag_Now_us(), true);
            }
        }

        TmEnd(APP_TASK_CONTROL);
    }
}

/* ------------------------------------------------------------------ */
/* RADIO task                                                          */
/* ------------------------------------------------------------------ */

static void RadioTask(void *arg)
{
    uint16_t sequence = 0U;
    uint32_t last_seq = 0U;
    uint32_t last_tx_us = 0U;
    uint32_t last_wait_seq = 0U;
    bool     have_tx = false;
    uint32_t last_probe_ms = 0U;
    uint32_t spi_err_seen = 0U;
    uint8_t  frame[RADIO_MANAGER_PAYLOAD_SIZE];
    uint32_t restore_retry_ms = 0U;
    uint32_t restore_backoff_ms = APP_RADIO_BACKOFF_MIN_MS;

    (void)arg;

    HAL_NVIC_SetPriority(NRF24_IRQ_EXTI_IRQn, APP_IRQ_PRIO_NRF_IRQ, 0U);
    HAL_NVIC_EnableIRQ(NRF24_IRQ_EXTI_IRQn);

    for (;;)
    {
        bool busy = RadioManager_IsBusy();
        uint32_t bits = 0U;
        bool irq;
        uint32_t t_wake;

        /* IRQ is primary. While TX is active, round the configured 2500 us fallback up to the
         * 1 ms RTOS tick (3 ms); ADC/control frame notifications and IRQs wake this task sooner.
         * Keep the existing effective wait/priority so the RC control schedule is unchanged. */
        (void)xTaskNotifyWait(0U, 0xFFFFFFFFUL, &bits,
                              busy ? pdMS_TO_TICKS((APP_RADIO_POLL_FALLBACK_US + 999U) / 1000U)
                                   : pdMS_TO_TICKS(20));

        TmBegin(APP_TASK_RADIO);
        t_wake = Diag_Now_us();

        /* ---- suspend handshake (supervisor re-initialises the chip) ---- */
        if ((bits & EVT_RADIO_SUSPEND) != 0U)
        {
            s_radio_suspended = true;
            (void)xTaskNotify(s_h[APP_TASK_SUPERVISOR], EVT_SUP_ACK, eSetBits);

            do
            {
                bits = 0U;
                (void)xTaskNotifyWait(0U, 0xFFFFFFFFUL, &bits, portMAX_DELAY);
            } while ((bits & EVT_RADIO_RESUME) == 0U);

            s_radio_suspended = false;
            have_tx = false;
            spi_err_seen = g_radio_debug.spi_errors;
            TmEnd(APP_TASK_RADIO);
            continue;
        }

        irq = ((bits & EVT_RADIO_IRQ) != 0U);
        if (irq)
        {
            uint32_t d = (uint32_t)(t_wake - RadioManager_LastIrqUs());
            g_app_latency.irq_to_radio_last = d;
            Max32(&g_app_latency.irq_to_radio_max, d);
        }

        /* ---- 1. completion of the packet in flight ---- */
        if (RadioManager_IsBusy())
        {
            if (RadioManager_Service(irq))
            {
                switch (g_radio_debug.last_result)
                {
                    case RADIO_RESULT_SUCCESS:
                        s_last_ack_us = Diag_Now_us();
                        s_ever_acked = true;
                        break;
                    case RADIO_RESULT_TIMEOUT:
                    case RADIO_RESULT_CLEANUP_FAILED:
                        s_radio_fault_events++;
                        Diag_LogError(DIAG_ERR_RADIO_TIMEOUT, xTaskGetTickCount());
                        break;
                    default:
                        break;
                }
            }
        }
        else if (irq)
        {
            /* stale IRQ flags while idle: clear so the next edge is seen */
            uint8_t st;
            (void)NRF24_ReadClearIrq(NRF24_STATUS_TX_DS | NRF24_STATUS_MAX_RT, &st);
        }

        {
            uint32_t e = g_radio_debug.spi_errors;
            if (e != spi_err_seen)
            {
                spi_err_seen = e;
                s_radio_fault_events++;
                Diag_LogError(DIAG_ERR_RADIO_SPI, xTaskGetTickCount());
            }
        }

        busy = RadioManager_IsBusy();

        /* ---- operating-mode gate (Bluetooth HID mode) ----
         * RC mode: one volatile read, nothing else changes. Hold: the packet in flight was just
         * completed above; power the nRF24 down once and stay parked. Release: re-initialise
         * with the unchanged RadioManager_Config (RTOS delays, like the Supervisor recovery). */
        if (s_mode_hold != 0U)
        {
            if (!busy && (s_mode_state != (uint8_t)APP_RADIO_MODE_PARKED))
            {
                (void)NRF24_PowerDown();            /* CE low first: no emission even if the write fails */
                have_tx = false;
                s_mode_state = (uint8_t)APP_RADIO_MODE_PARKED;
                restore_backoff_ms = APP_RADIO_BACKOFF_MIN_MS;
            }
            TmEnd(APP_TASK_RADIO);
            continue;
        }
        if (s_mode_state != (uint8_t)APP_RADIO_MODE_RUNNING)
        {
            /* Restore after a hold. RUNNING is published ONLY if RadioManager_Init() succeeded.
             * On failure the state stays RESTORING (the mode controller reports it, nothing is
             * transmitted) and the init is retried with a bounded exponential back-off. */
            uint32_t now_ms = xTaskGetTickCount();

            if ((s_mode_state == (uint8_t)APP_RADIO_MODE_PARKED) ||
                ((int32_t)(now_ms - restore_retry_ms) >= 0))
            {
                s_mode_state = (uint8_t)APP_RADIO_MODE_RESTORING;
                if (RadioManager_Init())
                {
                    have_tx = false;
                    last_probe_ms = xTaskGetTickCount();
                    spi_err_seen = g_radio_debug.spi_errors;
                    restore_backoff_ms = APP_RADIO_BACKOFF_MIN_MS;
                    s_mode_state = (uint8_t)APP_RADIO_MODE_RUNNING;
                }
                else
                {
                    s_restore_fail++;
                    Diag_LogError(DIAG_ERR_RADIO_RECOVERY, xTaskGetTickCount());
                    restore_retry_ms = xTaskGetTickCount() + restore_backoff_ms;
                    restore_backoff_ms *= 2U;
                    if (restore_backoff_ms > APP_RADIO_BACKOFF_MAX_MS) { restore_backoff_ms = APP_RADIO_BACKOFF_MAX_MS; }
                }
            }
            TmEnd(APP_TASK_RADIO);
            continue;
        }

        /* diagnostics: a fresh frame is ready but the radio is still busy with an old one */
        if (busy)
        {
            AppFrame w;

            FrameRead(&w);
            if ((w.seq != 0U) && (w.seq != last_seq))
            {
                if (w.seq != last_wait_seq)
                {
                    last_wait_seq = w.seq;
                    g_app_latency.frames_waited_for_radio++;
                }
                /* v3.1: ARC = 3 retries must never delay newer stick data. The frame in flight is
                 * stale now: abort it (if it is already older than APP_RADIO_ABORT_MIN_AGE_US) so
                 * the new frame below goes out immediately. */
                if (RadioManager_AbortStale(Diag_Now_us()))
                {
                    busy = RadioManager_IsBusy();
                    if (g_radio_debug.last_result == (uint8_t)RADIO_RESULT_SUCCESS)
                    {
                        s_last_ack_us = Diag_Now_us();      /* the frame was ACKed just before the abort */
                        s_ever_acked = true;
                    }
                }
            }
        }

        /* ---- 2. runtime configuration + periodic health probe ---- */
        if (!busy && (g_radio_debug.initialized != 0U))
        {
            uint32_t now_ms = xTaskGetTickCount();

            (void)RadioManager_ApplyPending();

            if ((uint32_t)(now_ms - last_probe_ms) >= APP_RADIO_HEALTH_PERIOD_MS)
            {
                last_probe_ms = now_ms;
                if (RadioManager_Probe() != 0U) { s_radio_fault_events++; }
            }
        }

        /* ---- 3. send the newest frame (never an old one) ---- */
        if (!busy && !s_tx_paused && (g_radio_debug.initialized != 0U))
        {
            AppFrame f;

            FrameRead(&f);

            if ((f.seq != 0U) && (f.seq != last_seq))
            {
                if (RCProtocol_Encode(&f.c, sequence, frame, sizeof(frame)) == RC_PROTOCOL_OK)
                {
                    if (RadioManager_TryTransmit(frame, (uint8_t)sizeof(frame)))
                    {
                        uint32_t t = Diag_Now_us();
                        uint32_t d;

                        if (have_tx && ((f.seq - last_seq) > 1U))
                        {
                            g_app_latency.frames_superseded += (f.seq - last_seq - 1U);
                        }
                        sequence++;
                        last_seq = f.seq;
                        g_app_latency.frames_sent++;

                        d = (uint32_t)(t - f.publish_us);
                        g_app_latency.publish_to_tx_last = d;
                        Max32(&g_app_latency.publish_to_tx_max, d);

                        d = (uint32_t)(t - f.sample_us);
                        g_app_latency.sample_to_tx_last = d;
                        Max32(&g_app_latency.sample_to_tx_max, d);
                        if (d >= APP_LATENCY_BUDGET_US) { g_app_latency.sample_to_tx_over_budget++; }
                        if (d >  APP_LATENCY_TARGET_US) { g_app_latency.sample_to_tx_over_target++; }
                        {
                            uint32_t bin = d / APP_LATENCY_HIST_BIN_US;
                            if (bin >= APP_LATENCY_HIST_BINS) { bin = APP_LATENCY_HIST_BINS - 1U; }
                            g_app_latency.sample_to_tx_hist[bin]++;
                        }
                        if ((g_app_latency.sample_to_tx_min == 0U) ||
                            (d < g_app_latency.sample_to_tx_min))
                        {
                            g_app_latency.sample_to_tx_min = d;
                        }

                        if (have_tx)
                        {
                            uint32_t p = (uint32_t)(t - last_tx_us);
                            g_app_latency.tx_period_last = p;
                            if ((g_app_latency.tx_period_min == 0U) ||
                                (p < g_app_latency.tx_period_min))
                            {
                                g_app_latency.tx_period_min = p;
                            }
                            Max32(&g_app_latency.tx_period_max, p);
                            if (p > ((APP_RADIO_PERIOD_US * 3U) / 2U))
                            {
                                g_app_latency.tx_late_periods++;
                            }
                        }
                        last_tx_us = t;
                        have_tx = true;
                    }
                    else if (g_radio_debug.last_result == (uint8_t)RADIO_RESULT_SPI_ERROR)
                    {
                        s_radio_fault_events++;
                    }
                    else
                    {
                        /* busy / fifo flush: retried with the next frame */
                    }
                }
            }
        }

        TmEnd(APP_TASK_RADIO);
    }
}

/* ------------------------------------------------------------------ */
/* KEYS task: keypad, buttons, encoder @ 1 ms                          */
/* ------------------------------------------------------------------ */

static void KeysTask(void *arg)
{
    Matrix_State mx;
    Button_State bt;
    Rotary_State rt;
    TickType_t last;

    (void)arg;

    PinDebug_Init(Matrix_KeymapValid());          /* Live Expressions: g_pin_dbg */
    Matrix_StateInit(&mx);
    Buttons_StateInit(&bt, (uint8_t)BOARD_BUTTON_COUNT);
    Rotary_StateInit(&rt);
#ifdef APP_PIN_PROBE
    PinProbe_HwInit();                            /* wiring finder: Live Expressions: g_pin_probe */
#else
    Matrix_HwInit();
#endif
    Buttons_HwInit();
    Rotary_HwInit();

    last = xTaskGetTickCount();

    for (;;)
    {
        Matrix_Event me[4];
        Button_Event be[4];
        uint32_t now;
        uint8_t n;
        uint8_t btn_raw, enc_pins;
        int8_t d;

        vTaskDelayUntil(&last, pdMS_TO_TICKS(APP_KEYS_PERIOD_MS));
        TmBegin(APP_TASK_KEYS);
        now = xTaskGetTickCount();

#ifdef APP_PIN_PROBE
        PinProbe_HwStep();                        /* keypad pins are probe lines: no key events */
        n = 0U;
#else
        n = Matrix_Scan(&mx, now, me, 4U);
#endif
        for (uint8_t i = 0U; i < n; i++) { ButtonActions_OnMatrixEvent(&me[i], now); }

        btn_raw = Buttons_ReadRaw();
        n = Buttons_Feed(&bt, btn_raw, now, be, 4U);
        for (uint8_t i = 0U; i < n; i++) { ButtonActions_OnButtonEvent(&be[i], now); }

        enc_pins = Rotary_ReadPins();
        d = Rotary_Feed(&rt, enc_pins);

        PinDebug_Sample((uint16_t)GPIOA->IDR, (uint16_t)GPIOB->IDR, (uint16_t)GPIOC->IDR,
                        enc_pins, btn_raw, Buttons_StableMask(&bt), rt.illegal);

        if (d != 0)
        {
            UiCmd c;
            PinDebug_OnEncoder(d);
            c.type = (uint8_t)UI_CMD_ENCODER;
            c.value = d;
            (void)UiCmd_Post(&c);
        }

        ButtonActions_Tick(now);
        TmEnd(APP_TASK_KEYS);
    }
}

bool UiCmd_Post(const UiCmd *cmd)
{
    if ((s_ui_q == NULL) || (cmd == NULL)) { return false; }

    PinDebug_OnUiCmd(cmd->type);                      /* Live Expressions: g_pin_dbg.last_ui_cmd */

    if (xQueueSendToBack(s_ui_q, cmd, 0U) != pdTRUE)
    {
        Diag_LogError(DIAG_ERR_UI_QUEUE_FULL, xTaskGetTickCount());
        return false;
    }
    if (s_h[APP_TASK_UI] != NULL)
    {
        (void)xTaskNotify(s_h[APP_TASK_UI], EVT_UI_CMD, eSetBits);
    }
    return true;
}

/* ------------------------------------------------------------------ */
/* SUPERVISOR task                                                     */
/* ------------------------------------------------------------------ */

static void BuildStatus(AppStatus *st, bool link_up, uint32_t age_ms,
                        bool batt_valid, bool batt_low, uint16_t mv, uint32_t warn)
{
    uint8_t sw = ButtonActions_GetSwitchBits();

    (void)memset(st, 0, sizeof(*st));
    st->link_up = link_up;
    st->link_ever_up = s_ever_acked;
    st->last_ack_age_ms = age_ms;
    st->link_quality_pct = g_radio_debug.link_quality_pct;
    st->radio_ok = (g_radio_debug.initialized != 0U) && !s_radio_recovering;
    st->radio_recovering = s_radio_recovering;
    st->radio_recoveries = s_radio_recoveries;
    st->adc_ok = (s_adc_state == (uint8_t)APP_ADC_RUNNING);
    st->battery_enabled = s_batt_enabled;
    st->battery_valid = batt_valid;
    st->battery_low = batt_low;
    st->battery_mV = mv;
    if (mv <= APP_BATT_MIN_MV) { st->battery_pct = 0U; }
    else if (mv >= APP_BATT_MAX_MV) { st->battery_pct = 100U; }
    else { st->battery_pct = (uint8_t)(((uint32_t)(mv - APP_BATT_MIN_MV) * 100U) /
                                       (APP_BATT_MAX_MV - APP_BATT_MIN_MV)); }
    st->arm_enabled = (s_arm_switch >= 1U) && (s_arm_switch <= INPUT_SWITCH_COUNT);
    st->armed = st->arm_enabled && ((sw & (1U << (s_arm_switch - 1U))) != 0U);
    st->warnings = warn;
    st->cpu_load_pct = s_cpu_load;
    st->store_state = s_store_state;
    st->store_dirty = Settings_IsDirty();
    st->store_needs_erase = Settings_NeedsErase();
}

static bool RecoverRadio(void)
{
    uint32_t bits = 0U;
    bool ok;

    s_radio_recovering = true;
    s_radio_recoveries++;
    Diag_LogError(DIAG_ERR_RADIO_RECOVERY, xTaskGetTickCount());

    /* ask the radio task to stop touching SPI1, wait for its ack */
    (void)xTaskNotifyWait(0U, 0xFFFFFFFFUL, &bits, 0U);   /* drop stale */
    (void)xTaskNotify(s_h[APP_TASK_RADIO], EVT_RADIO_SUSPEND, eSetBits);

    bits = 0U;
    (void)xTaskNotifyWait(0U, 0xFFFFFFFFUL, &bits, pdMS_TO_TICKS(20));
    if ((bits & EVT_SUP_ACK) == 0U)
    {
        s_radio_recovering = false;           /* radio task unresponsive */
        return false;
    }

    ok = RadioManager_Init();                 /* RTOS delays inside */

    (void)xTaskNotify(s_h[APP_TASK_RADIO], EVT_RADIO_RESUME, eSetBits);
    s_radio_recovering = false;
    return ok;
}

static void SupervisorTask(void *arg)
{
    TickType_t last;
    uint32_t score = 0U;
    uint32_t fault_seen = 0U;
    uint32_t backoff_ms = APP_RADIO_BACKOFF_MIN_MS;
    uint32_t next_recover_ms = 0U;
    bool prev_up = false;
    uint32_t batt_low_cnt = 0U;
    bool batt_low = false;
    bool gate_prev = false;      /* operating-mode gate seen last pass */

    (void)arg;
    last = xTaskGetTickCount();

    Watchdog_Start();
    Watchdog_MonitorReset();

    for (;;)
    {
        uint32_t bits = 0U;
        uint32_t now_ms, age_ms, warn = 0U;
        bool link_up, batt_valid;
        Input_State in;
        uint32_t ev;
        bool mode_gate;

        (void)xTaskNotifyWait(0U, 0xFFFFFFFFUL, &bits,
                              pdMS_TO_TICKS(APP_SUPERVISOR_PERIOD_MS));
        TmBegin(APP_TASK_SUPERVISOR);
        now_ms = xTaskGetTickCount();
        (void)last;

        /* Bluetooth HID mode: the nRF24 is parked ON PURPOSE. No radio recovery, no link alarms. */
        mode_gate = (s_mode_hold != 0U) || (s_mode_state != (uint8_t)APP_RADIO_MODE_RUNNING);
        if (mode_gate) { score = 0U; fault_seen = s_radio_fault_events; }

        /* ---------------- radio fault scoring + recovery ---------------- */
        ev = s_radio_fault_events;
        if (ev != fault_seen)
        {
            fault_seen = ev;
            score += APP_RADIO_FAULT_PENALTY;
        }
        else if (score > 0U)
        {
            score--;
        }

        if (((g_radio_debug.initialized == 0U) || (score >= APP_RADIO_FAULT_TRIP)) &&
            ((int32_t)(now_ms - next_recover_ms) >= 0) && !mode_gate)
        {
            if (RecoverRadio())
            {
                score = 0U;
                backoff_ms = APP_RADIO_BACKOFF_MIN_MS;
                fault_seen = s_radio_fault_events;
            }
            else
            {
                backoff_ms *= 2U;
                if (backoff_ms > APP_RADIO_BACKOFF_MAX_MS) { backoff_ms = APP_RADIO_BACKOFF_MAX_MS; }
            }
            next_recover_ms = xTaskGetTickCount() + backoff_ms;
        }

        /* ---------------- link status ---------------- */
        if (s_ever_acked)
        {
            age_ms = (uint32_t)(Diag_Now_us() - s_last_ack_us) / 1000U;
        }
        else
        {
            age_ms = 0xFFFFFFFFUL;
        }
        link_up = s_ever_acked && (age_ms < s_link_timeout_ms);

        if (mode_gate)
        {
            if (!gate_prev) { BuzzerManager_SetAlert(BUZZER_EVENT_LINK_LOST, false); }
            link_up = false;                  /* no RF link by design: no alert on entry or on return */
            prev_up = false;
        }
        gate_prev = mode_gate;

        if (link_up && !prev_up)
        {
            BuzzerManager_Play(BUZZER_EVENT_LINK_CONNECTED, now_ms);
        }
        else if (!link_up && prev_up)
        {
            BuzzerManager_SetAlert(BUZZER_EVENT_LINK_LOST, true);
        }
        prev_up = link_up;

        if (!link_up && !mode_gate) { warn |= APP_WARN_LINK_LOST; }

        /* ---------------- battery ---------------- */
        InputProcessor_GetSnapshot(&in);
        batt_valid = s_batt_enabled && (in.batt_mV > 1000U);

        if (batt_valid)
        {
            if (!batt_low)
            {
                if (in.batt_mV < s_batt_warn_mv) { batt_low_cnt++; } else { batt_low_cnt = 0U; }
                if (batt_low_cnt >= 100U)         /* 1 s below threshold */
                {
                    batt_low = true;
                    BuzzerManager_SetAlert(BUZZER_EVENT_LOW_BATTERY, true);
                }
            }
            else if (in.batt_mV > (uint16_t)(s_batt_warn_mv + 100U))
            {
                batt_low = false;
                batt_low_cnt = 0U;
                BuzzerManager_SetAlert(BUZZER_EVENT_LOW_BATTERY, false);
            }
            else
            {
                /* stay low (hysteresis) */
            }
        }
        else if (batt_low)
        {
            batt_low = false;
            BuzzerManager_SetAlert(BUZZER_EVENT_LOW_BATTERY, false);
        }
        if (batt_low) { warn |= APP_WARN_LOW_BATTERY; }

        /* ---------------- other warnings ---------------- */
        if (s_adc_state != (uint8_t)APP_ADC_RUNNING) { warn |= APP_WARN_INPUT_INVALID; }
        if ((s_adc_state != (uint8_t)APP_ADC_RUNNING) && (g_app_latency.frames_published != 0U))
        {
            warn |= APP_WARN_FAILSAFE;
        }
        if (((g_radio_debug.initialized == 0U) && !mode_gate) || s_radio_recovering) { warn |= APP_WARN_RADIO_FAULT; }
        if (g_sh1106.ready == 0U) { warn |= APP_WARN_DISPLAY_FAULT; }
        if ((s_store_state == (uint8_t)STORE_FAIL) || Settings_NeedsErase()) { warn |= APP_WARN_STORAGE; }

        {
            AppStatus st;
            BuildStatus(&st, link_up, age_ms, batt_valid, batt_low, in.batt_mV, warn);
            RTOS_ENTER_CRITICAL();
            s_status = st;
            RTOS_EXIT_CRITICAL();
        }

        /* ---------------- hardware watchdog ----------------
         * Feed only while every critical task keeps running. */
        {
            static const AppTaskId k_mon[] =
            {
                APP_TASK_RADIO, APP_TASK_CONTROL, APP_TASK_KEYS,
                APP_TASK_UI, APP_TASK_SUPERVISOR
            };
            uint32_t runs[sizeof(k_mon) / sizeof(k_mon[0])];

            for (uint32_t i = 0U; i < (sizeof(k_mon) / sizeof(k_mon[0])); i++)
            {
                runs[i] = g_app_stats[k_mon[i]].runs;
            }

            if (Watchdog_MonitorCheck(now_ms, runs,
                                      (uint8_t)(sizeof(k_mon) / sizeof(k_mon[0]))))
            {
                Watchdog_Feed();
            }
        }

        TmEnd(APP_TASK_SUPERVISOR);
    }
}

/* ------------------------------------------------------------------ */
/* UI task                                                             */
/* ------------------------------------------------------------------ */

static void UiTask(void *arg)
{
    (void)arg;

    SH1106_SetNotify(DisplayNotifyFromIsr);

    for (;;)
    {
        uint32_t bits = 0U;
        UiCmd cmd;
        UI_Context ctx;
        uint32_t now;

        (void)xTaskNotifyWait(0U, 0xFFFFFFFFUL, &bits, pdMS_TO_TICKS(APP_UI_PERIOD_MS));
        TmBegin(APP_TASK_UI);
        now = xTaskGetTickCount();

        while (xQueueReceive(s_ui_q, &cmd, 0U) == pdTRUE)
        {
            UIManager_HandleCommand(&cmd, now);
        }

        InputProcessor_GetSnapshot(&ctx.input);
        ControlManager_GetSnapshot(&ctx.control);
        AppTasks_GetStatus(&ctx.status);
        ctx.key_mask = ButtonActions_GetKeyMask();
        ctx.flight_mode = ButtonActions_GetFlightMode();
        ctx.flight_mode_active = ButtonActions_FlightModeActive();
        ctx.model_idx = Settings_ActiveModel();

        (void)UIManager_Update(&ctx, now);
        SH1106_Service(now);

        TmEnd(APP_TASK_UI);
    }
}

/* ------------------------------------------------------------------ */
/* DIAG task: CPU load, stacks, flash commits                          */
/* ------------------------------------------------------------------ */

static void DiagTask(void *arg)
{
    TickType_t last = xTaskGetTickCount();

    (void)arg;

    for (;;)
    {
        uint32_t bits = 0U;
        uint16_t pct[DIAG_MAX_TRACKED];
        uint8_t n = 0U;
        uint32_t now;

        (void)last;
        (void)xTaskNotifyWait(0U, 0xFFFFFFFFUL, &bits, pdMS_TO_TICKS(APP_DIAG_PERIOD_MS));
        TmBegin(APP_TASK_DIAG);
        now = xTaskGetTickCount();

        if ((uint32_t)(now - last) >= APP_DIAG_PERIOD_MS)
        {
            last = now;
            s_cpu_load = Diag_RunStatsWindow(pct, &n);
            for (uint8_t i = 0U; (i < n) && (i < APP_TASK_COUNT); i++)
            {
                g_app_stats[i].cpu_x10 = pct[i];
                g_app_stats[i].stack_free_words =
                    (uint32_t)uxTaskGetStackHighWaterMark(s_h[i]);
            }
        }

        /* ---- configuration storage ---- */
        {
            uint8_t req = s_save_req;
            bool autosave = Settings_IsDirty() && !Settings_NeedsErase() &&
                ((uint32_t)(now - Settings_LastChangeMs()) >= APP_STORE_AUTOSAVE_MS);

            if ((req != 0U) || autosave)
            {
                bool erase_ok = (req == 2U);
                Store_Result r;

                s_save_req = 0U;

                if (erase_ok)
                {
                    /* Erase stalls the CPU ~1-2 s: stop transmitting first
                     * (receiver failsafe), never while armed. */
                    AppStatus st;
                    AppTasks_GetStatus(&st);

                    if (st.armed) { erase_ok = false; }
                    else
                    {
                        s_tx_paused = true;
                        vTaskDelay(pdMS_TO_TICKS(10));
                    }
                }

                r = Settings_Commit(erase_ok);

                if (erase_ok) { s_tx_paused = false; }

                s_store_state = (uint8_t)r;
                if (r == STORE_FAIL) { Diag_LogError(DIAG_ERR_STORE_FAIL, now); }
                if (r == STORE_OK) { BuzzerManager_Play(BUZZER_EVENT_SUCCESS, now); }
            }
        }

        TmEnd(APP_TASK_DIAG);
    }
}

/* ------------------------------------------------------------------ */
/* public API                                                          */
/* ------------------------------------------------------------------ */

void AppTasks_GetStatus(AppStatus *out)
{
    RTOS_ENTER_CRITICAL();
    *out = s_status;
    RTOS_EXIT_CRITICAL();
}

bool AppTasks_AdcHealthy(void)
{
    return s_adc_state == (uint8_t)APP_ADC_RUNNING;
}

void AppTasks_RadioHold(bool hold)
{
    s_mode_hold = hold ? 1U : 0U;
    if (s_h[APP_TASK_RADIO] != NULL)
    {
        (void)xTaskNotify(s_h[APP_TASK_RADIO], 0U, eNoAction);   /* wake it now; no event bits */
    }
}

uint8_t AppTasks_RadioModeState(void)
{
    return s_mode_state;
}

uint32_t AppTasks_RadioRestoreFailures(void)
{
    return s_restore_fail;
}

void AppTasks_SetLinkTimeout(uint16_t ms)
{
    if ((ms >= 100U) && (ms <= 5000U)) { s_link_timeout_ms = ms; }
}

void AppTasks_SetBattery(bool enabled, uint16_t warn_mv)
{
    s_batt_enabled = enabled;
    if ((warn_mv >= 2500U) && (warn_mv <= 20000U)) { s_batt_warn_mv = warn_mv; }
}

void AppTasks_SetArmSwitch(uint8_t a)
{
    s_arm_switch = (a <= INPUT_SWITCH_COUNT) ? a : 0U;
}

void AppTasks_RequestSave(bool allow_erase)
{
    s_save_req = allow_erase ? 2U : 1U;
    if (s_h[APP_TASK_DIAG] != NULL)
    {
        (void)xTaskNotify(s_h[APP_TASK_DIAG], EVT_DIAG_WAKE, eSetBits);
    }
}

void AppTasks_ClearStoreResult(void)
{
    s_store_state = (uint8_t)STORE_NOTHING;
}

void AppTasks_Fatal(AppFatalCode code)
{
    g_fatal_code = (uint32_t)code;
    __disable_irq();
    /* Nobody feeds the watchdog from here on: it resets the transmitter
     * (a fatal error before the Supervisor started is covered as well). */
    Watchdog_Start();
    for (;;) { __NOP(); }
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask; (void)pcTaskName;
    AppTasks_Fatal(APP_FATAL_STACK_OVERFLOW);
}

void vApplicationMallocFailedHook(void)
{
    AppTasks_Fatal(APP_FATAL_MALLOC);
}

static bool Create(AppTaskId id, void (*fn)(void *), const char *name,
                   StackType_t *stk, uint32_t words, UBaseType_t prio)
{
    s_h[id] = xTaskCreateStatic(fn, name, words, NULL, prio, stk, &s_tcb[id]);
    if (s_h[id] == NULL) { return false; }

    Diag_RegisterTask((void *)s_h[id]);
    g_app_stats[id].min_period_us = 0xFFFFFFFFUL;
    return true;
}

bool AppTasks_Start(void)
{
    (void)memset((void *)g_app_stats, 0, sizeof(g_app_stats));
    (void)memset((void *)&g_app_adc, 0, sizeof(g_app_adc));
    (void)memset((void *)&g_app_latency, 0, sizeof(g_app_latency));
    (void)memset(&s_status, 0, sizeof(s_status));

    Diag_RunStatsInit();

    s_ui_q = xQueueCreateStatic(UI_QUEUE_LEN, sizeof(UiCmd), s_ui_q_buf, &s_ui_q_cb);
    if (s_ui_q == NULL) { return false; }

    /* Slot order == AppTaskId order (Diag_RegisterTask). */
    return Create(APP_TASK_RADIO,      RadioTask,      "radio", s_stk_radio,   APP_STACK_RADIO_WORDS,      APP_PRIO_RADIO)
        && Create(APP_TASK_CONTROL,    ControlTask,    "ctrl",  s_stk_control, APP_STACK_CONTROL_WORDS,    APP_PRIO_CONTROL)
        && Create(APP_TASK_BUZZER,     BuzzerManager_Task, "buzz", s_stk_buzzer, APP_STACK_BUZZER_WORDS,  APP_PRIO_BUZZER)
        && Create(APP_TASK_UI,         UiTask,         "ui",    s_stk_ui,      APP_STACK_UI_WORDS,         APP_PRIO_UI)
        && Create(APP_TASK_INPUT,      InputTask,      "input", s_stk_input,   APP_STACK_INPUT_WORDS,      APP_PRIO_INPUT)
        && Create(APP_TASK_KEYS,       KeysTask,       "keys",  s_stk_keys,    APP_STACK_KEYS_WORDS,       APP_PRIO_KEYS)
        && Create(APP_TASK_SUPERVISOR, SupervisorTask, "super", s_stk_sup,     APP_STACK_SUPERVISOR_WORDS, APP_PRIO_SUPERVISOR)
        && Create(APP_TASK_DIAG,       DiagTask,       "diag",  s_stk_diag,    APP_STACK_DIAG_WORDS,       APP_PRIO_DIAG);
}
