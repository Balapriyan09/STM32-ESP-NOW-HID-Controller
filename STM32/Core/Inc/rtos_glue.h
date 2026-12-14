/*
 * rtos_glue.h - critical sections usable BEFORE and AFTER the scheduler
 * starts, and buildable on the host.
 *
 * Why not taskENTER_CRITICAL() directly: before vTaskStartScheduler()
 * FreeRTOS' uxCriticalNesting holds 0xaaaaaaaa, so an enter/exit pair
 * never restores BASEPRI; the HAL tick (priority 15) would stay masked
 * and HAL_Delay() would hang during the boot sequence.
 *
 * These helpers raise BASEPRI to configMAX_SYSCALL_INTERRUPT_PRIORITY
 * (masks every interrupt that may call FreeRTOS APIs, i.e. priority
 * >= 5) with an own nesting counter. Keep sections below ~1 us.
 */
#ifndef RTOS_GLUE_H
#define RTOS_GLUE_H

#ifdef HOST_TEST
  #define RTOS_ENTER_CRITICAL()  ((void)0)
  #define RTOS_EXIT_CRITICAL()   ((void)0)
#else
  void Rtos_EnterCritical(void);
  void Rtos_ExitCritical(void);
  #define RTOS_ENTER_CRITICAL()  Rtos_EnterCritical()
  #define RTOS_EXIT_CRITICAL()   Rtos_ExitCritical()
#endif

#endif
