/**
 ******************************************************************************
 * @file    idle_meter.c
 * @author  Renato Soriano
 * @brief   Chapter 8 - a gauge of spare CPU time, with no FreeRTOS hook
 *
 * @details See idle_meter.h for how a priority-0 task shares the idle
 *          task's time and why that replaces the idle hook.
 ******************************************************************************
 */

#include "idle_meter.h"
#include "FreeRTOS.h"
#include "task.h"

/* Written only by the meter task, read by any task. One aligned 32-bit
 * store or load cannot be torn on the Cortex-M4, so readers need no lock;
 * volatile forces a real store on every pass and a real load in every
 * reader. */
static volatile uint32_t s_passes = 0U;

/* -------------------------------------------------------------------------
 * idle_meter_task
 *
 * Counts forever and never blocks. That is safe only at priority 0: any
 * other task that becomes ready preempts it on the spot, so it can never
 * starve application work. At priority 1 or more the same loop would
 * starve every task at its own priority and below.
 *
 * argument  unused (NULL from xTaskCreate)
 * ------------------------------------------------------------------------- */
static void idle_meter_task(void *argument)
{
    (void)argument;
    for (;;)
    {
        s_passes++;
    }
}

/* -------------------------------------------------------------------------
 * idle_meter_start
 * ------------------------------------------------------------------------- */
int idle_meter_start(void)
{
    const BaseType_t ok = xTaskCreate(idle_meter_task, "IdleMeter",
                                      IDLE_METER_STACK_WORDS, NULL,
                                      tskIDLE_PRIORITY, NULL);
    return (ok == pdPASS) ? 0 : -1;
}

/* -------------------------------------------------------------------------
 * idle_meter_count
 * ------------------------------------------------------------------------- */
uint32_t idle_meter_count(void)
{
    return s_passes;
}
