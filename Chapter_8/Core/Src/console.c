/**
 ******************************************************************************
 * @file    console.c
 * @author  Renato Soriano
 * @brief   Chapter 8 - one UART console shared safely by many tasks
 *
 * @details See console.h. The UART itself is driven by the unchanged
 *          Chapter 7 driver, uart_driver_dma.c; this file only decides who
 *          may use it and when.
 *
 *          Every public function follows the same three-step shape:
 *            1. decide whether locking is needed (scheduler running and
 *               mutex created);
 *            2. take the mutex, blocking as long as necessary;
 *            3. do the whole job, then give the mutex back.
 *          The mutex is always given back on every path, including the
 *          error path of console_write_dma(). A mutex that is never given
 *          back would leave every other printing task Blocked forever.
 ******************************************************************************
 */

#include "console.h"
#include "semphr.h"
#include "task.h"
#include "uart_driver_dma.h"
#include <stdarg.h>
#include <stdio.h>
#include <stddef.h>

/* The lock, and the buffer it protects. s_line is touched only by the task
 * that holds s_lock, which is what makes a single static buffer safe.
 *   s_lock  FreeRTOS mutex; NULL until console_init() succeeds
 *   s_line  formatting buffer for console_printf(); static so a long line
 *           costs no task stack */
static SemaphoreHandle_t s_lock = NULL;
static char              s_line[CONSOLE_LINE_MAX];

/* -------------------------------------------------------------------------
 * scheduler_running
 *
 * Before osKernelStart() there are no tasks to compete with, and taking a
 * mutex would record a meaningless holder, so the console writes directly.
 *
 * Returns 1 once the scheduler has started (running or suspended), else 0.
 * ------------------------------------------------------------------------- */
static int scheduler_running(void)
{
    return (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) ? 1 : 0;
}

/* -------------------------------------------------------------------------
 * console_init
 *
 * xSemaphoreCreateMutex() returns a mutex that is available ("given") from
 * the start, unlike xSemaphoreCreateBinary(), which starts empty. That is
 * the right default for a lock: the first task to ask gets it at once.
 * ------------------------------------------------------------------------- */
int console_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    if (s_lock == NULL)
    {
        return -1;
    }

    /* A name for the debugger: with the queue registry (QUEUE_REGISTRY_SIZE
     * in the .ioc), STM32CubeIDE's FreeRTOS Task List shows "console" in the
     * Event Object column of a task waiting for the lock, instead of the
     * mutex's address. It costs one registry slot and no run time. */
    vQueueAddToRegistry(s_lock, "console");
    return 0;
}

/* -------------------------------------------------------------------------
 * console_write
 * ------------------------------------------------------------------------- */
TickType_t console_write(const char *text)
{
    if (text == NULL)
    {
        return 0U;
    }

    /* Startup path (or console_init() never called): one thread, no lock. */
    if ((s_lock == NULL) || (scheduler_running() == 0))
    {
        (void)uart2_write_string(text);
        return 0U;
    }

    /* Measure the wait in ticks around the take. portMAX_DELAY means "wait
     * forever": the task is Blocked, not spinning, until the holder gives
     * the mutex back, and then it is the highest-priority waiter that gets
     * it. The return value can be ignored because with portMAX_DELAY (and
     * INCLUDE_vTaskSuspend enabled) the take only returns once it succeeds. */
    const TickType_t asked = xTaskGetTickCount();
    (void)xSemaphoreTake(s_lock, portMAX_DELAY);   /* blocks, never spins */
    const TickType_t waited = xTaskGetTickCount() - asked;

    (void)uart2_write_string(text);                /* whole line, uninterrupted */

    (void)xSemaphoreGive(s_lock);
    return waited;
}

/* -------------------------------------------------------------------------
 * console_printf
 *
 * The lock is taken BEFORE formatting, not just before sending, because
 * s_line is shared. If two tasks formatted into it at the same time, one
 * would overwrite the other's half-built line.
 * ------------------------------------------------------------------------- */
void console_printf(const char *fmt, ...)
{
    if (fmt == NULL)
    {
        return;
    }

    /* Remember whether this call took the lock, so it gives back exactly
     * what it took even if the scheduler state could change in between. */
    const int locked = ((s_lock != NULL) && (scheduler_running() != 0)) ? 1 : 0;
    if (locked != 0)
    {
        (void)xSemaphoreTake(s_lock, portMAX_DELAY);
    }

    /* vsnprintf() never writes past sizeof(s_line) and always terminates
     * the string, so an over-long line is cut short rather than corrupting
     * memory. */
    va_list args;
    va_start(args, fmt);
    (void)vsnprintf(s_line, sizeof(s_line), fmt, args);
    va_end(args);
    (void)uart2_write_string(s_line);

    if (locked != 0)
    {
        (void)xSemaphoreGive(s_lock);
    }
}

/* -------------------------------------------------------------------------
 * console_write_dma
 *
 * Holds the mutex for the whole transfer, not just for starting it. The
 * transmit stream is one resource, like the UART itself: a second task that
 * started a DMA send while the first was still running would be refused by
 * the driver (or, with a different driver, would overwrite the transfer in
 * flight).
 * ------------------------------------------------------------------------- */
int console_write_dma(const char *text, uint16_t len)
{
    if ((text == NULL) || (len == 0U))
    {
        return -1;
    }

    const int locked = ((s_lock != NULL) && (scheduler_running() != 0)) ? 1 : 0;
    if (locked != 0)
    {
        (void)xSemaphoreTake(s_lock, portMAX_DELAY);
    }

    int result = 0;
    if (uart2_dma_send((const uint8_t *)text, len) != UART_OK)
    {
        result = -1;                    /* still falls through to the give */
    }
    else
    {
        /* The Chapter 7 driver reports completion through a flag that its DMA
         * callback clears, not through a callback of ours. Sleeping one tick
         * between checks keeps this task Blocked, and the CPU available to
         * every other task, for almost all of the transfer: a 100-byte line
         * takes about 8.7 ms at 115200 baud. Before the scheduler runs there
         * is nothing to yield to, so the check spins instead. */
        while (uart2_dma_tx_busy() != 0)
        {
            if (locked != 0)
            {
                vTaskDelay(1U);
            }
        }
    }

    if (locked != 0)
    {
        (void)xSemaphoreGive(s_lock);
    }
    return result;
}
