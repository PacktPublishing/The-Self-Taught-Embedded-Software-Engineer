/**
 ******************************************************************************
 * @file    idle_meter.h
 * @author  Renato Soriano
 * @brief   Chapter 8 - a gauge of spare CPU time, with no FreeRTOS hook
 *
 * @target  STM32F446RE - Nucleo-F446RE (ARM Cortex-M4)
 *
 * @details The idle task runs only when no other task is ready, so "how
 *          often does idle-priority code get the CPU?" is a direct gauge of
 *          spare CPU time. FreeRTOS offers the idle hook for that, but
 *          enabling it makes STM32CubeMX write an empty
 *          vApplicationIdleHook() into the generated freertos.c, and any
 *          code of ours would then need editing that file.
 *
 *          This module reaches the same number without touching a generated
 *          file. idle_meter_start() creates one ordinary task at
 *          tskIDLE_PRIORITY (0), the idle task's own priority, whose only job
 *          is to count. It never blocks, so it is ready whenever the idle task
 *          is, and the two share whatever CPU time the application leaves:
 *
 *            - With configIDLE_SHOULD_YIELD = 1 (the FreeRTOS default,
 *              which the generated FreeRTOSConfig.h leaves alone), the idle
 *              task gives the CPU away at once whenever another priority-0
 *              task is ready, so the meter receives almost all of the spare
 *              time.
 *            - The idle task still gets a turn on every tick (time slicing),
 *              which it needs: it frees the memory of deleted tasks.
 *            - Any task of priority 1 or more preempts the meter instantly,
 *              so the count only grows in the gaps the application leaves.
 *
 *          The count is a gauge, not a measurement: one pass of the loop
 *          takes a different number of cycles at -O0 and -O2. Compare
 *          readings from the same build only.
 ******************************************************************************
 */

#ifndef IDLE_METER_H
#define IDLE_METER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/** Stack of the meter task in words. It calls nothing, so the minimum is
 *  plenty. */
#define IDLE_METER_STACK_WORDS   (128U)

/**
 * @brief  Create the meter task at tskIDLE_PRIORITY. Call once, before
 *         osKernelStart().
 * @return 0 on success, -1 if the FreeRTOS heap could not hold the task.
 */
int idle_meter_start(void);

/**
 * @brief  Number of meter loop passes since the task started.
 *
 *         Subtract two readings to get a rate; unsigned arithmetic handles
 *         the wrap after 2^32 passes. A large rate means the tasks spend most
 *         of their time Blocked; 0 means some task of priority 1 or more
 *         never lets the CPU go.
 *
 * @return The current pass count (0 before the scheduler starts).
 */
uint32_t idle_meter_count(void);

#ifdef __cplusplus
}
#endif

#endif /* IDLE_METER_H */
