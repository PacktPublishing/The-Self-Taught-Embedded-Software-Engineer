/**
 ******************************************************************************
 * @file    rtos_button.c
 * @author  Renato Soriano
 * @brief   Chapter 8 - B1 user button delivered to a task through a binary
 *          semaphore given from the EXTI interrupt
 *
 * @details See rtos_button.h. Reuses exti_driver (Chapter 4), gpio_driver
 *          (Chapter 4), and cycle_counter (Chapter 7) unchanged.
 *
 *          State shared between the interrupt and the task is kept to the
 *          minimum: the semaphore (which FreeRTOS protects itself) and one
 *          32-bit timestamp. A single aligned 32-bit store or load cannot be
 *          torn on the Cortex-M4, so the timestamp needs volatile but no
 *          critical section.
 ******************************************************************************
 */

#include "rtos_button.h"
#include "semphr.h"
#include "task.h"
#include "exti_driver.h"
#include "gpio_driver.h"
#include "cycle_counter.h"
#include <stddef.h>

#define BTN_PORT    GPIOC       /* B1 is wired to PC13 on the Nucleo-64    */
#define BTN_PIN     (13U)       /* reads 0 while pressed (pull-up to 3V3)  */

/* Binary semaphore the ISR gives and the waiting task takes. NULL until
 * rtos_button_init() succeeds; every function checks before using it. */
static SemaphoreHandle_t s_edge = NULL;

/* Cycle count of the last edge, written in the ISR and read by the task. */
static volatile uint32_t s_edge_cycles = 0U;

/* Edge-to-task latency of the last press in microseconds, written by the
 * task in rtos_button_wait_press() and read through the getter. */
static volatile uint32_t s_latency_us  = 0U;

/* -------------------------------------------------------------------------
 * on_b1_edge  (interrupt context, called from EXTI15_10_IRQHandler)
 *
 * Two things only: timestamp the edge and give the semaphore. If the give
 * woke a task with a higher priority than the one this interrupt preempted,
 * portYIELD_FROM_ISR() requests a context switch for the moment the
 * interrupt returns, so the button task runs next instead of at the next
 * tick.
 *
 * Only FromISR functions may be called here. The ordinary xSemaphoreGive()
 * could try to block or switch tasks from inside an interrupt, which the
 * kernel does not allow.
 * ------------------------------------------------------------------------- */
static void on_b1_edge(void)
{
    /* Set to pdTRUE by the give if, and only if, it made a task Ready that
     * outranks the task this interrupt interrupted. Must start pdFALSE. */
    BaseType_t woken = pdFALSE;

    s_edge_cycles = cycle_counter_now();            /* start of the latency */

    /* A second give before the task has taken the first one fails quietly:
     * a binary semaphore is either empty or full. That is the bounce
     * filter's first half. */
    (void)xSemaphoreGiveFromISR(s_edge, &woken);

    /* Pends PendSV if woken is pdTRUE; the switch happens as the interrupt
     * returns, so the woken task is the very next thing to run. */
    portYIELD_FROM_ISR(woken);
}

/* -------------------------------------------------------------------------
 * rtos_button_init
 * ------------------------------------------------------------------------- */
int rtos_button_init(void)
{
    s_edge = xSemaphoreCreateBinary();      /* created empty: nothing pending */
    if (s_edge == NULL)
    {
        return -1;
    }

    /* A name for the debugger: the FreeRTOS Task List shows "B1" as the
     * Event Object of the task waiting for a press, instead of an address. */
    vQueueAddToRegistry(s_edge, "B1");

    /* Priority first, then arm. The NVIC keeps the priority whether the line
     * is enabled or not, and exti_pc13_init() is what enables it. Swapping
     * these two lines leaves a short window in which a press would reach
     * xSemaphoreGiveFromISR() at priority 0 and trip configASSERT(). */
    NVIC_SetPriority(EXTI15_10_IRQn, RTOS_BUTTON_IRQ_PRIORITY);
    exti_pc13_init(on_b1_edge);
    return 0;
}

/* -------------------------------------------------------------------------
 * rtos_button_wait_press
 * ------------------------------------------------------------------------- */
int rtos_button_wait_press(TickType_t timeout)
{
    if (s_edge == NULL)
    {
        return 0;
    }

    /* The task sleeps here. It becomes Ready the instant the ISR gives the
     * semaphore, or when the timeout expires, whichever comes first. */
    if (xSemaphoreTake(s_edge, timeout) != pdTRUE)
    {
        return 0;                                    /* timed out */
    }

    /* First thing after waking: how long did the scheduler take to get
     * here from the edge? Measured before the settle delay below, which
     * would otherwise be counted too. */
    s_latency_us = cycle_counter_elapsed_us(s_edge_cycles);

    /* Sleep through the bounce instead of spinning, then throw away the
     * gives that the bounce edges added while this task was asleep. A take
     * with a timeout of 0 never blocks: it empties the semaphore if it is
     * full and returns at once if it is not. */
    vTaskDelay(pdMS_TO_TICKS(RTOS_BUTTON_SETTLE_MS));
    (void)xSemaphoreTake(s_edge, 0U);

    /* Still low after the settle time: a press. High: release bounce. */
    return (gpio_read_pin(BTN_PORT, BTN_PIN) == GP_LOW) ? 1 : 0;
}

/* -------------------------------------------------------------------------
 * rtos_button_wake_latency_us
 * ------------------------------------------------------------------------- */
uint32_t rtos_button_wake_latency_us(void)
{
    return s_latency_us;
}
