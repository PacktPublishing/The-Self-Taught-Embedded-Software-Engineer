/**
 ******************************************************************************
 * @file    busy_work.h
 * @author  Renato Soriano
 * @brief   Chapter 8 - burn a known amount of CPU time inside a task
 *
 * @target  STM32F446RE - Nucleo-F446RE (ARM Cortex-M4)
 *
 * @details Exercises 8.2 and 8.3b need tasks that genuinely compute for a
 *          set time, so that preemption has something to interrupt. A delay
 *          will not do: vTaskDelay() blocks, and a loop that watches the tick
 *          count measures wall-clock time, so a task preempted for 200 ms
 *          would come back and find its "work" already done.
 *
 *          busy_work_ms() therefore counts loop iterations, not time. A task
 *          that is preempted halfway through simply resumes counting where
 *          it stopped, exactly like real computation would. The number of
 *          iterations per millisecond depends on the clock, the compiler, and
 *          the optimization level, so it is measured once at startup by
 *          busy_work_calibrate() instead of being guessed.
 *
 *          The difference matters most in Exercise 8.3b. There, the Low task
 *          holds a lock for 50 ms of work while the Med task takes the CPU
 *          away from it for 200 ms. With a time-based "work" loop, Low would
 *          finish the moment Med let it run again and the inversion would
 *          look shorter than it is. With counted work, Low still owes the
 *          rest of its 50 ms, which is exactly what real code would owe.
 *
 *          This is a teaching tool, not a production pattern. Real firmware
 *          never spins to pass time; Chapter 4 replaced exactly this kind of
 *          loop with a timer.
 *
 *          Typical use, from inside a task:
 *              busy_work_calibrate();     once, before other tasks compete
 *              busy_work_ms(5U);          5 ms of this task's own CPU time
 ******************************************************************************
 */

#ifndef BUSY_WORK_H
#define BUSY_WORK_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/**
 * @brief  Measure how many loop iterations fit in one millisecond of CPU
 *         time. Takes about 100 ms.
 *
 *         Call it from a task while no other task is ready to run, or the
 *         measurement includes their time and every later busy_work_ms()
 *         call comes out short. The exercises call it from the
 *         highest-priority task right after the scheduler starts, before
 *         the other tasks have anything to do.
 *
 * @note   Needs the scheduler running: it waits for the tick count to
 *         change, and before osKernelStart() it never does, so the call
 *         would never return.
 */
void busy_work_calibrate(void);

/**
 * @brief  Compute for @p ms milliseconds of this task's own CPU time.
 *
 *         While a higher-priority task preempts it, the count simply pauses,
 *         so the wall-clock time this call takes is @p ms plus however long
 *         other tasks held the CPU. The task stays Ready or Running for the
 *         whole call; it never blocks.
 *
 * @param  ms  Milliseconds of work. 0 returns at once.
 * @note   Before busy_work_calibrate() has run, a fixed placeholder rate
 *         (FALLBACK_LOOPS in busy_work.c, 1000 per ms) is used. It matches
 *         no real build, so uncalibrated work has the wrong length.
 *         Always calibrate first.
 */
void busy_work_ms(uint32_t ms);

/**
 * @brief  Calibration result, for printing.
 * @return Loop iterations per millisecond, or 0 until calibrated.
 */
uint32_t busy_work_loops_per_ms(void);

#ifdef __cplusplus
}
#endif

#endif /* BUSY_WORK_H */
