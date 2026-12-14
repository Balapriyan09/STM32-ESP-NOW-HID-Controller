/*
 * app_boot.c - see app_boot.h
 */
#include "app_boot.h"
#include "main.h"
#include "cmsis_os.h"
#include "board_config.h"
#include "app_config.h"
#include "app_tasks.h"
#include "diag.h"
#include "board_inputs.h"
#include "input_processor.h"
#include "control_manager.h"
#include "button_actions.h"
#include "buzzer_manager.h"
#include "radio_manager.h"
#include "sh1106.h"
#include "ui_manager.h"
#include "settings_store.h"
#include "settings_apply.h"
#include "bluetooth_task.h"
#ifdef APP_TEST_MODE
#include "board_tests.h"
#endif

volatile uint32_t g_boot_stage;

static bool HalTickRunning(void);
static void Stage(BootStage s) { g_boot_stage = (uint32_t)s; }

/*
 * FreeRTOS and interrupts BEFORE the scheduler runs
 * -------------------------------------------------
 * Creating a queue or task, or sending to a queue, enters a FreeRTOS
 * critical section. Before vTaskStartScheduler() the port keeps its nesting
 * counter at 0xAAAAAAAA, so leaving that critical section does NOT lift the
 * interrupt mask: BASEPRI stays at configMAX_SYSCALL_INTERRUPT_PRIORITY
 * (0x50) until the scheduler starts. The HAL time base (TIM10, priority 15)
 * is masked by it, uwTick stops, and every HAL_Delay() / HAL timeout that
 * follows waits forever - the display and radio init then "hang".
 *
 * The boot code therefore lifts the mask itself after each such call. This
 * is safe here: until the scheduler starts, the only interrupt that can fire
 * is the HAL tick (it never calls FreeRTOS); the nRF IRQ is disabled and the
 * ADC/TIM3 are started later by the input task.
 * Do not call this after AppTasks_Start(): from there on, a DMA/timer
 * interrupt that notifies a task must wait for the scheduler.
 */
static void InterruptsOn(void)
{
    __set_BASEPRI(0U);
}

static void RequireTick(void)
{
    if (!HalTickRunning())
    {
        AppTasks_Fatal(APP_FATAL_HAL_TICK);
    }
}

static void Boot(const char *stage, uint8_t pct)
{
    UIManager_BootUpdate(stage, pct, false, HAL_GetTick());
    (void)SH1106_FlushBlocking();
}

void App_EarlyInit(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    Stage(BOOT_STAGE_EARLY);
}

/*
 * HAL_Delay() and every HAL timeout depend on the time-base timer (TIM10)
 * interrupt. If it is not running (wrong NVIC/IRQ-handler setup after a
 * project regeneration) the first HAL_Delay() would hang silently and the
 * display would simply stay dark. Detect that with the DWT counter, which
 * does not depend on any interrupt, and stop with a visible fatal code.
 */
static bool HalTickRunning(void)
{
    uint32_t t0 = HAL_GetTick();
    uint32_t c0 = DWT->CYCCNT;
    uint32_t span = SystemCoreClock / 50U;            /* 20 ms */

    while ((uint32_t)(DWT->CYCCNT - c0) < span)
    {
        if (HAL_GetTick() != t0) { return true; }
    }
    return false;
}

void App_Init(void)
{
    if (!HalTickRunning())
    {
        AppTasks_Fatal(APP_FATAL_HAL_TICK);
    }
    Stage(BOOT_STAGE_TICK_OK);

    Board_InitInputs();                 /* keypad / encoder / buttons from board_pins.h */

    /* CubeMX-generated MX_GPIO_Init enables the nRF IRQ line immediately;
     * keep it off until the radio task has configured the module. */
    HAL_NVIC_DisableIRQ(NRF24_IRQ_EXTI_IRQn);
    __HAL_GPIO_EXTI_CLEAR_IT(NRF24_IRQ_Pin);
    HAL_NVIC_ClearPendingIRQ(NRF24_IRQ_EXTI_IRQn);

    if (HAL_TIM_Base_Start(&htim2) != HAL_OK)         /* 1 MHz timestamp */
    {
        AppTasks_Fatal(APP_FATAL_TIMER);
    }
    Stage(BOOT_STAGE_TIMER);

#ifdef APP_TEST_MODE
    BoardTest_Run();                                  /* never returns */
#endif

    /* configuration: flash log or defaults, then push into subsystems */
    Settings_Init();
    InputProcessor_Init();
    ControlManager_Init();
    ButtonActions_Init();
    Stage(BOOT_STAGE_SETTINGS);

    if (!BuzzerManager_Init())          /* creates a queue -> critical section */
    {
        AppTasks_Fatal(APP_FATAL_BUZZER);
    }
    InterruptsOn();
    RequireTick();                      /* the tick must still run from here on */
    Stage(BOOT_STAGE_BUZZER);

    Settings_ApplySystem();
    Settings_ApplyModel(Settings_ActiveModel());

    /* display + boot screen (blocking I2C is fine before the scheduler).
     * A missing/dead display is NOT fatal: the UI task keeps retrying and
     * g_sh1106 (addr7, last_error, recovery_*) shows what is wrong. */
    UIManager_Init();
    (void)SH1106_Init();
    Stage(BOOT_STAGE_DISPLAY);
    Boot("INIT DISPLAY", 20U);
    BuzzerManager_Play(BUZZER_EVENT_BOOT, 0U);   /* queue send -> critical section */
    InterruptsOn();

    Boot("INIT RADIO", 50U);
    if (!RadioManager_Init())
    {
        Boot("RADIO FAIL - RETRY", 60U);   /* the supervisor keeps retrying */
    }
    InterruptsOn();
    RequireTick();
    Stage(BOOT_STAGE_RADIO);

    /* last screen drawn with blocking I2C. AppTasks_Start() creates tasks and
     * queues, so the interrupt mask comes back after it and nothing that waits
     * for the HAL tick may run from there on (the UI task flushes the rest). */
    UIManager_BootUpdate("READY", 100U, true, HAL_GetTick());
    (void)SH1106_FlushBlocking();

    if (!AppTasks_Start())
    {
        AppTasks_Fatal(APP_FATAL_TASKS);
    }
    if (!BtTask_Start())                /* Bluetooth HID mode task: idle until the mode key is held */
    {
        AppTasks_Fatal(APP_FATAL_TASKS);
    }
    Stage(BOOT_STAGE_TASKS);
    Stage(BOOT_STAGE_DONE);
}

void App_KernelReturned(void)
{
    AppTasks_Fatal(APP_FATAL_KERNEL_START);
}
