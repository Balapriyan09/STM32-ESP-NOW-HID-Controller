/*
 * app_boot.h - application start-up sequence.
 *
 * Lives OUTSIDE the CubeMX-managed files on purpose: main.c only calls
 * these three functions from its USER CODE blocks, so regenerating the
 * project from the .ioc can never break (or silently drop) the boot code.
 */
#ifndef APP_BOOT_H
#define APP_BOOT_H

#include <stdint.h>

/* Where the firmware is / where it stopped. Read it in the debugger
 * ("Live Expressions"): if the OLED stays dark, this tells you why. */
typedef enum
{
    BOOT_STAGE_RESET = 0,
    BOOT_STAGE_EARLY,          /* DWT cycle counter running              */
    BOOT_STAGE_TICK_OK,        /* HAL time base verified                 */
    BOOT_STAGE_TIMER,          /* TIM2 timestamp started                 */
    BOOT_STAGE_SETTINGS,       /* flash log read, subsystems configured  */
    BOOT_STAGE_BUZZER,
    BOOT_STAGE_DISPLAY,        /* SH1106_Init() finished (see g_sh1106)  */
    BOOT_STAGE_RADIO,
    BOOT_STAGE_TASKS,          /* application tasks created              */
    BOOT_STAGE_DONE            /* about to hand over to the scheduler    */
} BootStage;

extern volatile uint32_t g_boot_stage;

void App_EarlyInit(void);      /* main.c: USER CODE SysInit              */
void App_Init(void);           /* main.c: USER CODE 2                    */
void App_KernelReturned(void); /* main.c: USER CODE 3 (never expected)   */

#endif
