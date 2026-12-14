/*
 * watchdog.h - independent hardware watchdog (IWDG) + task-progress monitor
 *
 * The IWDG runs from the LSI oscillator and cannot be stopped once started.
 * The Supervisor task feeds it only while every monitored task keeps
 * making progress. A hung task, a fatal error (AppTasks_Fatal) or a dead
 * scheduler therefore ends in a reset instead of a silent, frozen
 * transmitter. The receiver's own failsafe covers the reboot time.
 *
 * Timeout (LSI 17..47 kHz, nominal 32 kHz): prescaler /64, reload 3000
 * -> nominal 6 s, 4.1 s at the fast LSI limit. That is deliberately longer
 * than the worst-case 128 KB sector erase (~2 s) of the settings store,
 * during which the CPU cannot run code or feed the watchdog.
 */
#ifndef WATCHDOG_H
#define WATCHDOG_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WDG_MAX_MONITORED   8U

extern volatile uint8_t  g_reset_by_watchdog;   /* 1 = last reset was an IWDG reset   */
extern volatile uint32_t g_wdg_feeds;           /* feeds performed                    */
extern volatile uint32_t g_wdg_withheld;        /* supervisor checks that found a hang */

/* Start the IWDG (idempotent). Also records and clears the reset cause. */
void Watchdog_Start(void);

/* Reload the counter. Harmless if the watchdog is not started yet. */
void Watchdog_Feed(void);

bool Watchdog_IsStarted(void);

/*
 * Task-progress monitor (pure logic, host-testable).
 * runs[i] must be a counter that increases whenever task i completes an
 * iteration. Every APP_WDG_CHECK_MS the counters are compared with the
 * previous window; a task whose counter did not move for
 * APP_WDG_STALE_WINDOWS consecutive windows makes the result false.
 * Between window boundaries the previous verdict is returned.
 */
void Watchdog_MonitorReset(void);
bool Watchdog_MonitorCheck(uint32_t now_ms, const uint32_t *runs, uint8_t count);

#ifdef __cplusplus
}
#endif

#endif /* WATCHDOG_H */
