/*
 * app_config.h
 *
 * Application-wide scheduling and policy configuration.
 * Assumes configTICK_RATE_HZ == 1000 (1 tick = 1 ms).
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>

/* ---------------------------------------------------------------
 * Clock plan (main.c): HSI 16 MHz -> PLL -> SYSCLK/HCLK/APB2 84 MHz,
 * APB1 42 MHz (timers 84 MHz). Define APP_USE_HSE=1 for a 25 MHz
 * crystal on PH0/PH1 instead.
 * --------------------------------------------------------------- */
#ifndef APP_USE_HSE
#define APP_USE_HSE                  0
#endif

/* ---------------------------------------------------------------
 * Hardware-timed sampling / radio cadence
 *
 * TIM3 TRGO triggers one 7-channel ADC scan every 250 us. DMA is
 * circular over TWO halves of APP_ADC_SCANS_PER_HALF scans. Each
 * half-transfer interrupt (every 2 ms, hardware timed) wakes the
 * Input task; the chain Input -> Control -> Radio then sends one
 * frame. So the 2 ms radio period is derived from a hardware
 * timer, not from the 1 kHz RTOS tick.
 * --------------------------------------------------------------- */
#define APP_ADC_TRIGGER_HZ           4000U
#define APP_ADC_SCANS_PER_HALF       8U
#define APP_RADIO_PERIOD_US          ((1000000U / APP_ADC_TRIGGER_HZ) * APP_ADC_SCANS_PER_HALF)
/* Latest N scans of each half are averaged (1..SCANS_PER_HALF).
 * Smaller N = lower latency, more noise. */
#define APP_ADC_AVG_SCANS            4U
/* Adaptive IIR: deltas above SNAP counts pass instantly. */
#define APP_ADC_SNAP_COUNTS          16
#define APP_ADC_IIR_SHIFT            2

/* ---------------------------------------------------------------
 * Task periods / timeouts (ms)
 * --------------------------------------------------------------- */
#define APP_KEYS_PERIOD_MS           1U
#define APP_SUPERVISOR_PERIOD_MS     10U
#define APP_UI_PERIOD_MS             10U
#define APP_DIAG_PERIOD_MS           100U
#define APP_INPUT_WAIT_MS            5U     /* no DMA half within this => ADC stalled */
#define APP_CONTROL_WAIT_MS          5U

/* ---------------------------------------------------------------
 * Task priorities (FreeRTOS numeric, higher = more urgent).
 * Same numbering as CMSIS-RTOS2 osPriority_t.
 * --------------------------------------------------------------- */
#define APP_PRIO_RADIO               40U   /* highest application priority   */
#define APP_PRIO_INPUT               36U   /* ADC DMA -> input state         */
#define APP_PRIO_CONTROL             35U   /* input -> channels -> frame     */
#define APP_PRIO_KEYS                32U   /* matrix / buttons / encoder     */
#define APP_PRIO_SUPERVISOR          28U   /* radio / link / fault supervisor*/
#define APP_PRIO_UI                  24U   /* UI + display                   */
#define APP_PRIO_BUZZER              20U
#define APP_PRIO_DIAG                12U   /* diagnostics, storage commits   */
#define APP_PRIO_BLUETOOTH           30U   /* v6: 14 -> 30. Still BELOW radio 40 / input 36 / control 35 / keys 32, so it cannot delay the RC path;
                                            * above supervisor 28 / UI 24 so an OLED redraw cannot add jitter to the 200 Hz BLE / ESP-NOW stream.
                                            * Blocked forever in RC mode (zero cost). Previous value 14: v3 (18 -> 14). Hardware check: T10/T12.
                                            * It must never preempt anything but Diag: the UART is polled, nothing here is urgent. */

/* Task stacks (32-bit words). Check g_app_stats[].stack_free_words. */
#define APP_STACK_RADIO_WORDS        320U
#define APP_STACK_INPUT_WORDS        256U
#define APP_STACK_CONTROL_WORDS      256U
#define APP_STACK_KEYS_WORDS         256U
#define APP_STACK_SUPERVISOR_WORDS   320U
#define APP_STACK_UI_WORDS           640U
#define APP_STACK_BUZZER_WORDS       192U
#define APP_STACK_DIAG_WORDS         320U
#define APP_STACK_BLUETOOTH_WORDS    384U  /* v3: 320 -> 384 (+256 B RAM). The TX queue is static (not on the stack); this keeps the margin of the
                                            * previous firmware. Verify g_bt_task.stack_free_words on hardware before trimming. */

/* ---------------------------------------------------------------
 * Interrupt priorities (NVIC group 4, 0 = most urgent).
 * Everything that calls FreeRTOS *FromISR must be >= 5
 * (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY).
 * --------------------------------------------------------------- */
#define APP_IRQ_PRIO_NRF_IRQ         5U
#define APP_IRQ_PRIO_ADC_DMA         6U
#define APP_IRQ_PRIO_I2C             8U

/* ---------------------------------------------------------------
 * Radio fault policy
 * Each radio-task iteration is scored (see supervisor):
 *   faulty -> score += PENALTY ;  clean -> score -= 1
 * score >= TRIP triggers controlled re-initialisation with
 * exponential back-off (re-init runs in the SUPERVISOR task,
 * never in the radio task, and uses RTOS delays, not spin waits).
 * --------------------------------------------------------------- */
#define APP_RADIO_FAULT_PENALTY      4U
#define APP_RADIO_FAULT_TRIP         12U
#define APP_RADIO_HEALTH_PERIOD_MS   500U
#define APP_RADIO_STALL_MS           40U
#define APP_RADIO_BACKOFF_MIN_MS     10U
#define APP_RADIO_BACKOFF_MAX_MS     200U
#define APP_RADIO_POLL_FALLBACK_US   2500U  /* poll STATUS if IRQ missed */

/* ---- Radio retry policy (v3.1) --------------------------------------------------------------
 * ARC = 3 retries at 2 / 1 Mbit/s (2 at 250 kbit/s). ARD = 250 us (500 us at 250 kbit/s).
 *
 * Why this is safe now: hardware capture with ARC = 3 showed the radio busy for up to ~1.9..2.0 ms
 * (4 attempts x ~500 us). A frame is only worth sending for ONE 2 ms period - the next one carries newer
 * stick data - but the nRF24 cannot start a new frame while it is still retrying the old one, so the
 * new frame waited (sample->TX 2.29 ms, tx_period_max 2135 us, frames superseded).
 *
 * v3.1 keeps ARC = 3 for link robustness and removes the side effect: when a fresh frame is ready and
 * the frame in flight is already older than APP_RADIO_ABORT_MIN_AGE_US, the radio task ABORTS the stale
 * frame (RadioManager_AbortStale: FLUSH_TX, counted in tx_aborted) and transmits the new one at once.
 * Retries therefore only ever use the idle time of the 2 ms slot and can never delay newer data.
 * Result: every frame still gets up to 4 attempts, but sample->TX stays near the ~0.3 ms chain delay
 * (bounded by APP_RADIO_ABORT_MIN_AGE_US + chain delay in the worst case).                          */
#define APP_RADIO_ARC_2MBPS          3U
#define APP_RADIO_ARC_1MBPS          3U
#define APP_RADIO_ARC_250KBPS        2U
#define APP_RADIO_RX_SETTLE_US       130U   /* per attempt: TX->RX turn-around, from the measurement */
#define APP_LATENCY_BUDGET_US        2000U  /* sample -> CE must stay below this (absolute acceptance limit) */
#define APP_LATENCY_TARGET_US        1800U  /* v3 engineering target: >= 200 us margin to the budget          */
#define APP_LATENCY_HIST_BIN_US       100U  /* v3: histogram bin width                                        */
#define APP_LATENCY_HIST_BINS          26U  /* bins 0..24 = 0..2499 us, bin 25 = >= 2500 us                   */

/* A frame in flight younger than this is never aborted (it is still inside its own slot).
 * Older + a newer frame waiting => abort. Must leave margin below the 2 ms period.              */
#define APP_RADIO_ABORT_MIN_AGE_US   1200U
#define APP_RADIO_ATTEMPT_US         500U   /* measured per attempt: ARD 250 us + packet + ACK window + settle */
_Static_assert(APP_RADIO_ABORT_MIN_AGE_US + 200U <= APP_RADIO_PERIOD_US,
               "abort age leaves less than 200 us margin in the frame period");
_Static_assert(APP_RADIO_ABORT_MIN_AGE_US >= APP_RADIO_ATTEMPT_US,
               "abort age below one attempt would cancel frames before their first retry");

/* Hardware watchdog (IWDG, LSI). Nominal 32 kHz / 64 = 500 Hz; reload 3000 = 6 s
 * (4.1 s at the fast LSI limit) - longer than a worst-case 2 s flash sector erase. */
#define APP_WDG_RELOAD               3000UL
#define APP_WDG_CHECK_MS             500U   /* task-progress window                     */
#define APP_WDG_STALE_WINDOWS        3U     /* windows without progress = hung (1.5 s)  */

/* Display recovery (UI task) */
#define APP_DISPLAY_RECOVERY_MIN_MS  250U
#define APP_DISPLAY_RECOVERY_MAX_MS  10000U
#define APP_DISPLAY_XFER_TIMEOUT_MS  25U

/* ADC supervision */
#define APP_ADC_STARTUP_TIMEOUT_MS   20U
#define APP_ADC_STALL_CYCLES         3U

/* Link policy defaults (user-configurable in Failsafe menu) */
#define APP_LINK_LOSS_TIMEOUT_MS     1000U
#define APP_DEFAULT_MODEL_NAME       "MODEL 1"
#define APP_DEFAULT_CONTROL_MODE     "MODE 2"

/* Battery */
#define APP_BATT_MIN_MV              3300U
#define APP_BATT_MAX_MV              4200U
#define APP_BATT_WARN_MV_DEFAULT     3400U

/* Persist: auto-save a dirty configuration after this idle time */
#define APP_STORE_AUTOSAVE_MS        5000U

/* Fatal-error diagnostics (main.c) */
typedef enum
{
    APP_FATAL_NONE = 0,
    APP_FATAL_KERNEL_INIT,     /* 1 osKernelInitialize failed        */
    APP_FATAL_TIMER,           /* 2 TIM2/TIM3 start                  */
    APP_FATAL_BUZZER,          /* 3 buzzer init                      */
    APP_FATAL_TASKS,           /* 4 task creation or ADC DMA start   */
    APP_FATAL_KERNEL_START,    /* 5 osKernelStart returned           */
    APP_FATAL_HAL,             /* 6 Error_Handler from HAL/MX init   */
    APP_FATAL_STACK_OVERFLOW,  /* 7 FreeRTOS stack overflow hook     */
    APP_FATAL_MALLOC,          /* 8 FreeRTOS malloc-failed hook      */
    APP_FATAL_HAL_TICK         /* 9 HAL time base (TIM10) not ticking */
} AppFatalCode;

#endif /* APP_CONFIG_H */
