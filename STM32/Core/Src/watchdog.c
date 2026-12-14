/*
 * watchdog.c - see watchdog.h
 *
 * Direct register access (no HAL_IWDG dependency, so the HAL IWDG driver
 * does not have to be present in the CubeIDE project).
 */
#include "watchdog.h"
#include "app_config.h"
#include "main.h"
#include <string.h>

#define WDG_KEY_ENABLE_ACCESS   0x5555UL
#define WDG_KEY_START           0xCCCCUL
#define WDG_KEY_RELOAD          0xAAAAUL
#define WDG_PR_DIV64            4UL

#ifndef RCC_CSR_IWDGRSTF
#define RCC_CSR_IWDGRSTF        (1UL << 29)
#endif
#ifndef RCC_CSR_RMVF
#define RCC_CSR_RMVF            (1UL << 24)
#endif
#ifndef DBGMCU_APB1_FZ_DBG_IWDG_STOP
#define DBGMCU_APB1_FZ_DBG_IWDG_STOP (1UL << 8)
#endif

volatile uint8_t  g_reset_by_watchdog;
volatile uint32_t g_wdg_feeds;
volatile uint32_t g_wdg_withheld;

static bool s_started;

/* ---------------- hardware ---------------- */

void Watchdog_Start(void)
{
    uint32_t guard;

    if (s_started) { return; }

    /* Reset cause, then clear the flags for the next reset. */
    g_reset_by_watchdog = ((RCC->CSR & RCC_CSR_IWDGRSTF) != 0U) ? 1U : 0U;
    RCC->CSR |= RCC_CSR_RMVF;

    /* Do not reset while a debugger halts the core. */
    DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;

    IWDG->KR  = WDG_KEY_ENABLE_ACCESS;
    IWDG->PR  = WDG_PR_DIV64;
    IWDG->RLR = APP_WDG_RELOAD;

    /* Wait (bounded) until the LSI domain has taken PR and RLR. */
    for (guard = 0U; (guard < 200000U) && ((IWDG->SR & 3UL) != 0U); guard++) { }

    IWDG->KR = WDG_KEY_RELOAD;
    IWDG->KR = WDG_KEY_START;
    s_started = true;
}

void Watchdog_Feed(void)
{
    IWDG->KR = WDG_KEY_RELOAD;
    g_wdg_feeds++;
}

bool Watchdog_IsStarted(void)
{
    return s_started;
}

/* ---------------- progress monitor ---------------- */

static uint32_t s_last[WDG_MAX_MONITORED];
static uint8_t  s_stale[WDG_MAX_MONITORED];
static uint32_t s_next_check_ms;
static bool     s_mon_init;
static bool     s_verdict = true;

void Watchdog_MonitorReset(void)
{
    (void)memset(s_last, 0, sizeof(s_last));
    (void)memset(s_stale, 0, sizeof(s_stale));
    s_mon_init = false;
    s_verdict = true;
    s_next_check_ms = 0U;
}

bool Watchdog_MonitorCheck(uint32_t now_ms, const uint32_t *runs, uint8_t count)
{
    uint8_t i;

    if ((runs == NULL) || (count > WDG_MAX_MONITORED)) { return false; }

    if (!s_mon_init)
    {
        for (i = 0U; i < count; i++) { s_last[i] = runs[i]; s_stale[i] = 0U; }
        s_next_check_ms = now_ms + APP_WDG_CHECK_MS;
        s_mon_init = true;
        s_verdict = true;
        return true;
    }

    if ((int32_t)(now_ms - s_next_check_ms) >= 0)
    {
        bool ok = true;

        for (i = 0U; i < count; i++)
        {
            if (runs[i] == s_last[i])
            {
                if (s_stale[i] < 255U) { s_stale[i]++; }
            }
            else
            {
                s_stale[i] = 0U;
            }
            s_last[i] = runs[i];

            if (s_stale[i] >= APP_WDG_STALE_WINDOWS) { ok = false; }
        }

        s_verdict = ok;
        s_next_check_ms = now_ms + APP_WDG_CHECK_MS;
        if (!ok) { g_wdg_withheld++; }
    }

    return s_verdict;
}
