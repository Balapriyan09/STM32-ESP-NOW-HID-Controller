#include "rtos_glue.h"
#include "main.h"
#include "FreeRTOSConfig.h"

static volatile uint32_t s_nest;
static volatile uint32_t s_saved_basepri;

void Rtos_EnterCritical(void)
{
    uint32_t prev = __get_BASEPRI();

    __set_BASEPRI(configMAX_SYSCALL_INTERRUPT_PRIORITY);
    __DSB();
    __ISB();

    if (s_nest == 0U) { s_saved_basepri = prev; }
    s_nest++;
}

void Rtos_ExitCritical(void)
{
    if (s_nest != 0U)
    {
        s_nest--;
        if (s_nest == 0U) { __set_BASEPRI(s_saved_basepri); }
    }
}
