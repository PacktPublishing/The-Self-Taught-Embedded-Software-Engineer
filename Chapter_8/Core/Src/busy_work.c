/**
 ******************************************************************************
 * @file    busy_work.c
 * @author  Renato Soriano
 * @brief   Chapter 8 - burn a known amount of CPU time inside a task
 *
 * @details See busy_work.h for why the work is counted in loop iterations
 *          rather than measured against the clock.
 *
 *          How the calibration works: wait for the tick count to change, so
 *          the measurement starts exactly on a tick boundary; then run the
 *          spin loop in chunks of CAL_CHUNK iterations, checking the tick
 *          count after each chunk, until CAL_WINDOW_MS have passed. The
 *          number of chunks completed, times the chunk size, divided by the
 *          window, is the rate. Checking the tick only between chunks keeps
 *          the check itself from dominating the loop being measured. The
 *          last chunk can run past the end of the window by up to one chunk.
 *          One chunk takes well under 1 ms on this board (how much under
 *          depends on the optimization level), so against the 100 ms window
 *          the rate comes out high by less than 1 %, close enough for a
 *          demo.
 ******************************************************************************
 */

#include "busy_work.h"
#include "FreeRTOS.h"
#include "task.h"

#define CAL_WINDOW_MS     (100U)     /* length of the calibration window   */
#define CAL_CHUNK         (1000U)    /* iterations between tick checks     */
#define FALLBACK_LOOPS    (1000U)    /* used only if never calibrated      */

/* Iterations of spin() per millisecond of CPU time on this build. Written
 * once by busy_work_calibrate(), read by every later busy_work_ms() call. */
static uint32_t s_loops_per_ms = 0U;

/* -------------------------------------------------------------------------
 * spin
 *
 * The loop counter is volatile so the compiler must perform every increment
 * and compare, at any optimization level. Without it the whole loop has no
 * visible effect and may be deleted.
 *
 * loops  number of iterations to execute
 * ------------------------------------------------------------------------- */
static void spin(uint32_t loops)
{
    for (volatile uint32_t i = 0U; i < loops; i++)
    {
        /* computing nothing, on purpose */
    }
}

/* -------------------------------------------------------------------------
 * busy_work_calibrate
 * ------------------------------------------------------------------------- */
void busy_work_calibrate(void)
{
    /* Start on a tick boundary so the window is a whole number of ticks.
     * Without this, the first tick could arrive anywhere from 0 to 1 ms
     * after the start, and the window would be up to 1 % short. */
    const TickType_t edge = xTaskGetTickCount();
    while (xTaskGetTickCount() == edge)
    {
    }

    /* Count whole chunks until the window has passed. The subtraction is
     * done in TickType_t, so it stays correct even if the tick count wraps
     * during the measurement. */
    const TickType_t start = xTaskGetTickCount();
    uint32_t chunks = 0U;
    while ((xTaskGetTickCount() - start) < pdMS_TO_TICKS(CAL_WINDOW_MS))
    {
        spin(CAL_CHUNK);
        chunks++;
    }

    /* Iterations per millisecond. chunks * CAL_CHUNK is the number of loop
     * iterations in the window. Each iteration takes at least one cycle, so
     * 100 ms at 16 MHz bounds it at 1.6 million, far from 32-bit overflow. */
    s_loops_per_ms = (chunks * CAL_CHUNK) / CAL_WINDOW_MS;
}

/* -------------------------------------------------------------------------
 * busy_work_ms
 *
 * One spin() call per millisecond rather than one long call: the result is
 * the same, and it keeps every loop count far from 32-bit overflow even for
 * long requests.
 * ------------------------------------------------------------------------- */
void busy_work_ms(uint32_t ms)
{
    const uint32_t per_ms = (s_loops_per_ms != 0U) ? s_loops_per_ms : FALLBACK_LOOPS;
    for (uint32_t m = 0U; m < ms; m++)
    {
        spin(per_ms);
    }
}

/* -------------------------------------------------------------------------
 * busy_work_loops_per_ms
 * ------------------------------------------------------------------------- */
uint32_t busy_work_loops_per_ms(void)
{
    return s_loops_per_ms;
}
