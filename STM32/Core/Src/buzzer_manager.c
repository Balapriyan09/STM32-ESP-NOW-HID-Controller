/*
 * buzzer_manager.c
 *
 *  Created on: Oct 15, 2026
 *      Author: Balapriyan
 *
 * Hardware: passive buzzer on PA8 = TIM1_CH1 (PWM). Counter clock is
 * set to ~1 MHz, the tone frequency is selected through ARR.
 */
#include "buzzer_manager.h"
#include "main.h"
#include "board_config.h"
#include "diag.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include <stddef.h>

#define BUZZER_TIMER_BASE_HZ       1000000UL
#define BUZZER_MIN_FREQUENCY_HZ    300U
#define BUZZER_MAX_FREQUENCY_HZ    4000U
#define BUZZER_QUEUE_LEN           8U

typedef struct { uint16_t frequency_hz; uint16_t duration_ms; } Seg;

typedef struct
{
    const Seg *segments;
    uint8_t    count;
    uint8_t    priority;
    bool       repeat;
} Pattern;

static const Seg s_boot[]  = {{900,80},{0,40},{1200,80},{0,40},{1600,140}};
static const Seg s_nav[]   = {{1800,25}};
static const Seg s_sel[]   = {{1400,75}};
static const Seg s_warn[]  = {{1000,120},{0,100},{1000,120}};
static const Seg s_fs[]    = {{700,180},{0,100},{700,180},{0,100},{700,180},{0,350}};
static const Seg s_conn[]  = {{1200,60},{0,40},{1600,90}};
static const Seg s_lost[]  = {{900,160},{0,120},{600,260},{0,400}};
static const Seg s_key[]   = {{2200,15}};
static const Seg s_lowb[]  = {{1000,150},{0,150},{1000,150},{0,1500}};
static const Seg s_err[]   = {{500,200},{0,80},{500,200}};
static const Seg s_ok[]    = {{1500,50},{0,30},{2000,70}};

#define ARR_LEN(a) ((uint8_t)(sizeof(a) / sizeof((a)[0])))

static bool GetPattern(Buzzer_Event e, Pattern *p)
{
    switch (e)
    {
        case BUZZER_EVENT_BOOT:           *p = (Pattern){s_boot, ARR_LEN(s_boot), 1U, false}; return true;
        case BUZZER_EVENT_NAVIGATION:     *p = (Pattern){s_nav,  ARR_LEN(s_nav),  1U, false}; return true;
        case BUZZER_EVENT_SELECT:         *p = (Pattern){s_sel,  ARR_LEN(s_sel),  2U, false}; return true;
        case BUZZER_EVENT_WARNING:        *p = (Pattern){s_warn, ARR_LEN(s_warn), 3U, false}; return true;
        case BUZZER_EVENT_FAILSAFE:       *p = (Pattern){s_fs,   ARR_LEN(s_fs),   5U, true};  return true;
        case BUZZER_EVENT_LINK_CONNECTED: *p = (Pattern){s_conn, ARR_LEN(s_conn), 4U, false}; return true;
        case BUZZER_EVENT_LINK_LOST:      *p = (Pattern){s_lost, ARR_LEN(s_lost), 4U, true};  return true;
        case BUZZER_EVENT_KEY:            *p = (Pattern){s_key,  ARR_LEN(s_key),  1U, false}; return true;
        case BUZZER_EVENT_LOW_BATTERY:    *p = (Pattern){s_lowb, ARR_LEN(s_lowb), 3U, true};  return true;
        case BUZZER_EVENT_ERROR:          *p = (Pattern){s_err,  ARR_LEN(s_err),  3U, false}; return true;
        case BUZZER_EVENT_SUCCESS:        *p = (Pattern){s_ok,   ARR_LEN(s_ok),   2U, false}; return true;
        default: return false;
    }
}

static bool IsUiSound(Buzzer_Event e)
{
    return (e == BUZZER_EVENT_NAVIGATION) || (e == BUZZER_EVENT_SELECT) ||
           (e == BUZZER_EVENT_KEY) || (e == BUZZER_EVENT_SUCCESS);
}

/* ---------------- queue ---------------- */

typedef enum { MSG_PLAY = 0, MSG_ALERT_ON, MSG_ALERT_OFF, MSG_STOP } MsgKind;
typedef struct { uint8_t kind; uint8_t event; } Msg;

static StaticQueue_t s_qcb;
static uint8_t       s_qbuf[BUZZER_QUEUE_LEN * sizeof(Msg)];
static QueueHandle_t s_q;

static volatile bool s_ui_sounds = true;

/* ---------------- state (Buzzer task only) ---------------- */

static bool     s_initialized;
static bool     s_busy;
static uint32_t s_tick_hz = BUZZER_TIMER_BASE_HZ;
static uint32_t s_seg_start_ms;
static Buzzer_Event s_cur_event;
static Pattern  s_cur;
static uint8_t  s_idx;
static uint16_t s_alert_mask;          /* bit = Buzzer_Event */

static void SetSilent(void)
{
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
}

static void SetTone(uint16_t hz)
{
    uint32_t period;

    if ((hz < BUZZER_MIN_FREQUENCY_HZ) || (hz > BUZZER_MAX_FREQUENCY_HZ))
    {
        SetSilent();
        return;
    }
    period = s_tick_hz / hz;
    if ((period < 2U) || (period > 65536U)) { SetSilent(); return; }

    __HAL_TIM_SET_AUTORELOAD(&htim1, period - 1U);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, period / 2U);
    __HAL_TIM_SET_COUNTER(&htim1, 0U);
    (void)HAL_TIM_GenerateEvent(&htim1, TIM_EVENTSOURCE_UPDATE);
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
}

static void ApplySegment(uint32_t now_ms)
{
    const Seg *s = &s_cur.segments[s_idx];

    s_seg_start_ms = now_ms;
    if (s->frequency_hz == 0U) { SetSilent(); } else { SetTone(s->frequency_hz); }
}

static void StartPattern(Buzzer_Event e, const Pattern *p, uint32_t now_ms)
{
    s_cur_event = e;
    s_cur = *p;
    s_idx = 0U;
    s_busy = true;
    ApplySegment(now_ms);
}

static void StopNow(void)
{
    SetSilent();
    s_busy = false;
}

/* Highest-priority active alert, or BUZZER_EVENT_COUNT if none. */
static Buzzer_Event BestAlert(void)
{
    Buzzer_Event best = BUZZER_EVENT_COUNT;
    uint8_t bp = 0U;

    for (uint8_t e = 0U; e < (uint8_t)BUZZER_EVENT_COUNT; e++)
    {
        Pattern p;
        if (((s_alert_mask & (1U << e)) != 0U) && GetPattern((Buzzer_Event)e, &p) &&
            (p.priority > bp))
        {
            bp = p.priority;
            best = (Buzzer_Event)e;
        }
    }
    return best;
}

static void HandlePlay(Buzzer_Event e, uint32_t now_ms)
{
    Pattern p;

    if (!GetPattern(e, &p)) { return; }

    if (e == BUZZER_EVENT_LINK_CONNECTED)
    {
        s_alert_mask &= (uint16_t)~(1U << BUZZER_EVENT_LINK_LOST);
    }
    if (p.repeat)                               /* repeating => alert */
    {
        s_alert_mask |= (uint16_t)(1U << e);
        if (s_busy && (s_cur_event == e)) { return; }
    }
    if (IsUiSound(e) && !s_ui_sounds) { return; }
    if (s_busy && (e == s_cur_event) && p.repeat) { return; }
    if (s_busy && (p.priority < s_cur.priority)) { return; }

    StartPattern(e, &p, now_ms);
}

static void HandleMsg(const Msg *m, uint32_t now_ms)
{
    Buzzer_Event e = (Buzzer_Event)m->event;

    switch (m->kind)
    {
        case MSG_PLAY:
            if (e < BUZZER_EVENT_COUNT) { HandlePlay(e, now_ms); }
            break;
        case MSG_ALERT_ON:
            if (e < BUZZER_EVENT_COUNT) { s_alert_mask |= (uint16_t)(1U << e); }
            break;
        case MSG_ALERT_OFF:
            if (e < BUZZER_EVENT_COUNT)
            {
                s_alert_mask &= (uint16_t)~(1U << e);
                if (s_busy && (s_cur_event == e)) { StopNow(); }
            }
            break;
        case MSG_STOP:
        default:
            s_alert_mask = 0U;
            StopNow();
            break;
    }
}

/* ---------------- public API ---------------- */

bool BuzzerManager_Init(void)
{
    RCC_ClkInitTypeDef cc;
    uint32_t lat;
    uint32_t tclk;
    uint32_t div;

    s_q = xQueueCreateStatic(BUZZER_QUEUE_LEN, sizeof(Msg), s_qbuf, &s_qcb);
    if (s_q == NULL) { return false; }

    s_initialized = false;
    s_busy = false;
    s_alert_mask = 0U;

    HAL_RCC_GetClockConfig(&cc, &lat);
    tclk = HAL_RCC_GetPCLK2Freq();
    if (cc.APB2CLKDivider != RCC_HCLK_DIV1) { tclk *= 2U; }
    if (tclk < BUZZER_TIMER_BASE_HZ) { return false; }

    div = (tclk + (BUZZER_TIMER_BASE_HZ / 2U)) / BUZZER_TIMER_BASE_HZ;
    if ((div == 0U) || (div > 65536U)) { return false; }
    s_tick_hz = tclk / div;

    __HAL_TIM_SET_PRESCALER(&htim1, div - 1U);
    __HAL_TIM_SET_AUTORELOAD(&htim1, 999U);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
    __HAL_TIM_SET_COUNTER(&htim1, 0U);
    (void)HAL_TIM_GenerateEvent(&htim1, TIM_EVENTSOURCE_UPDATE);
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);

    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK) { return false; }

    SetSilent();
    s_initialized = true;
    return true;
}

static void Enqueue(MsgKind k, Buzzer_Event e)
{
    Msg m;

    if (s_q == NULL) { return; }
    m.kind = (uint8_t)k;
    m.event = (uint8_t)e;

    if (xQueueSendToBack(s_q, &m, 0U) != pdTRUE)
    {
        Diag_LogError(DIAG_ERR_BUZZER_QUEUE_FULL, xTaskGetTickCount());
    }
}

void BuzzerManager_Play(Buzzer_Event event, uint32_t now_ms)
{
    (void)now_ms;
    Enqueue(MSG_PLAY, event);
}

void BuzzerManager_SetAlert(Buzzer_Event event, bool active)
{
    Enqueue(active ? MSG_ALERT_ON : MSG_ALERT_OFF, event);
}

void BuzzerManager_SetUiSounds(bool enabled)
{
    s_ui_sounds = enabled;
}

void BuzzerManager_Stop(void)
{
    Enqueue(MSG_STOP, BUZZER_EVENT_BOOT);
}

bool BuzzerManager_IsBusy(void)
{
    return s_busy;
}

uint32_t BuzzerManager_Service(uint32_t now_ms)
{
    uint32_t elapsed;
    uint32_t dur;

    if (!s_initialized) { return 0xFFFFFFFFUL; }

    if (s_busy)
    {
        elapsed = (uint32_t)(now_ms - s_seg_start_ms);
        dur = s_cur.segments[s_idx].duration_ms;

        if (elapsed >= dur)
        {
            s_idx++;
            if (s_idx >= s_cur.count)
            {
                if (s_cur.repeat &&
                    ((s_alert_mask & (1U << s_cur_event)) != 0U))
                {
                    s_idx = 0U;
                    ApplySegment(now_ms);
                }
                else
                {
                    StopNow();
                }
            }
            else
            {
                ApplySegment(now_ms);
            }
        }
    }

    if (!s_busy)
    {
        Buzzer_Event a = BestAlert();
        Pattern p;
        if ((a != BUZZER_EVENT_COUNT) && GetPattern(a, &p))
        {
            StartPattern(a, &p, now_ms);
        }
    }

    if (!s_busy) { return 0xFFFFFFFFUL; }

    elapsed = (uint32_t)(now_ms - s_seg_start_ms);
    dur = s_cur.segments[s_idx].duration_ms;
    return (elapsed >= dur) ? 1U : (dur - elapsed);
}

#ifdef HOST_TEST
/* Host tests only: do what the task loop does between Service() calls. */
void BuzzerManager_TestDrain(uint32_t now_ms)
{
    Msg m;
    while (xQueueReceive(s_q, &m, 0U) == pdTRUE) { HandleMsg(&m, now_ms); }
}
#endif

void BuzzerManager_Update(uint32_t now_ms)
{
    (void)BuzzerManager_Service(now_ms);
}

void BuzzerManager_Task(void *argument)
{
    (void)argument;

    for (;;)
    {
        uint32_t now = xTaskGetTickCount();
        uint32_t wait = BuzzerManager_Service(now);
        TickType_t ticks = (wait == 0xFFFFFFFFUL) ? portMAX_DELAY
                                                  : pdMS_TO_TICKS(wait);
        Msg m;

        if ((ticks == 0U) && (wait != 0xFFFFFFFFUL)) { ticks = 1U; }

        if (xQueueReceive(s_q, &m, ticks) == pdTRUE)
        {
            HandleMsg(&m, xTaskGetTickCount());
        }
    }
}
