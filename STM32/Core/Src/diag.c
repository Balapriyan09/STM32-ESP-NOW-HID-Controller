/*
 * diag.c - error log and run-time accounting.
 *
 * The trace hooks run inside the scheduler (context switch), so they
 * are kept to a few dozen cycles: one DWT read and a short table scan.
 */
#include "diag.h"
#include <string.h>

volatile Diag_ErrorLog g_diag_errors;

static Diag_TaskSlot s_slot[DIAG_MAX_TRACKED];
static uint8_t       s_slots_used;
static uint32_t      s_idle_total;
static uint32_t      s_idle_window;
static uint32_t      s_other_window;
static void         *s_current_tcb;
static uint32_t      s_in_cycles;
static uint32_t      s_window_start;
static bool          s_running;

void Diag_LogError(Diag_ErrorCode code, uint32_t now_ms)
{
    uint8_t h = g_diag_errors.head;

    if ((uint32_t)code < 16U)
    {
        g_diag_errors.count[code]++;
    }

    g_diag_errors.last_code[h] = (uint8_t)code;
    g_diag_errors.last_ms[h]   = now_ms;
    g_diag_errors.head = (uint8_t)((h + 1U) % DIAG_ERR_LOG_SIZE);
    g_diag_errors.total++;
}

void Diag_RunStatsInit(void)
{
    (void)memset(s_slot, 0, sizeof(s_slot));
    s_slots_used   = 0U;
    s_idle_total   = 0U;
    s_idle_window  = 0U;
    s_other_window = 0U;
    s_current_tcb  = 0;
    s_window_start = DWT->CYCCNT;
    s_running      = true;
}

void Diag_RegisterTask(void *task_handle)
{
    if ((task_handle != 0) && (s_slots_used < DIAG_MAX_TRACKED))
    {
        s_slot[s_slots_used].tcb = task_handle;
        s_slots_used++;
    }
}

void Diag_TraceSwitchedIn(void *tcb)
{
    s_current_tcb = tcb;
    s_in_cycles   = DWT->CYCCNT;
}

void Diag_TraceSwitchedOut(void)
{
    uint32_t d;

    if (!s_running || (s_current_tcb == 0))
    {
        return;
    }

    d = DWT->CYCCNT - s_in_cycles;

    for (uint8_t i = 0U; i < s_slots_used; i++)
    {
        if (s_slot[i].tcb == s_current_tcb)
        {
            s_slot[i].cycles_total  += d;
            s_slot[i].cycles_window += d;
            return;
        }
    }

    /* Unregistered tasks (idle, timer service): idle if lowest. */
    s_other_window += d;
}

uint8_t Diag_RunStatsWindow(uint16_t pct_x10_out[DIAG_MAX_TRACKED],
                            uint8_t *slots_used)
{
    uint32_t now   = DWT->CYCCNT;
    uint32_t total = now - s_window_start;
    uint32_t busy  = 0U;

    s_window_start = now;

    if (total == 0U)
    {
        return 0U;
    }

    for (uint8_t i = 0U; i < s_slots_used; i++)
    {
        uint32_t w = s_slot[i].cycles_window;
        s_slot[i].cycles_window = 0U;
        busy += w;

        if (pct_x10_out != 0)
        {
            uint64_t p = ((uint64_t)w * 1000ULL) / total;
            pct_x10_out[i] = (uint16_t)((p > 1000ULL) ? 1000U : (uint16_t)p);
        }
    }

    /* Everything not attributed to a registered task is idle/timer/
     * scheduler overhead. CPU load = registered-task time + ISR time is
     * not separable here, so report registered-task load. */
    s_idle_window = s_other_window;
    s_other_window = 0U;

    if (slots_used != 0)
    {
        *slots_used = s_slots_used;
    }

    {
        uint64_t l = ((uint64_t)busy * 100ULL) / total;
        return (uint8_t)((l > 100ULL) ? 100U : (uint8_t)l);
    }
}
