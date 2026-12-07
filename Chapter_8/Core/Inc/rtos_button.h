/**
 ******************************************************************************
 * @file    rtos_button.h
 * @author  Renato Soriano
 * @brief   Chapter 8 - B1 user button delivered to a task through a binary
 *          semaphore given from the EXTI interrupt
 *
 * @target  STM32F446RE - Nucleo-F446RE (ARM Cortex-M4)
 * @board   B1 on PC13 (EXTI line 13, active low, internal pull-up)
 *
 * @details This is the ISR-to-task signaling pattern of Section 8.3 in one
 *          small module. The Chapter 4 EXTI driver is reused unchanged: its
 *          callback still runs in interrupt context, but instead of setting a
 *          volatile flag for a super-loop to poll, it gives a binary
 *          semaphore. The task that waits on the semaphore stays Blocked,
 *          using no CPU at all, until the edge arrives, and the scheduler
 *          switches to it as the interrupt returns if it outranks the task
 *          that was running.
 *
 *          A binary semaphore holds at most one "give". Contact bounce
 *          produces several falling edges for one press; the extra gives find
 *          the semaphore already full and are absorbed. The waiting task then
 *          sleeps through the settle time and confirms the pin is still low,
 *          the edge-plus-level check from Chapter 7, without spinning.
 *
 *          One rule makes the whole pattern legal: an interrupt that calls a
 *          FreeRTOS FromISR function must have an NVIC priority value equal
 *          to or greater than configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY
 *          (5). The Chapter 4 driver never sets a priority, so the line would
 *          stay at 0, the most urgent value, and configASSERT() would stop
 *          the program inside the first give. rtos_button_init() sets it to
 *          RTOS_BUTTON_IRQ_PRIORITY before the line is armed.
 *
 *          The sequence of one press, end to end:
 *
 *            PC13 falls -> EXTI15_10_IRQHandler (exti_driver.c)
 *                       -> on_b1_edge(): timestamp, xSemaphoreGiveFromISR()
 *                       -> portYIELD_FROM_ISR(): switch on exit if needed
 *            waiting task returns from xSemaphoreTake() in
 *            rtos_button_wait_press(), sleeps RTOS_BUTTON_SETTLE_MS, drops
 *            any bounce gives, reads PC13: still low means a real press.
 *
 *          Typical use, inside a task loop:
 *              if (rtos_button_wait_press(portMAX_DELAY) != 0) { ... }
 ******************************************************************************
 */

#ifndef RTOS_BUTTON_H
#define RTOS_BUTTON_H

#ifdef __cplusplus
extern "C" {
#endif

#include "FreeRTOS.h"
#include <stdint.h>

/** NVIC priority for EXTI15_10. Lower numbers are more urgent; FreeRTOS
 *  allows FromISR calls only from 5 (the syscall boundary) to 15. Written
 *  as an expression of the FreeRTOS setting, not as the literal 6, so it
 *  follows the .ioc if LIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY ever changes.
 *  One step below the boundary leaves 5 free for an interrupt that must
 *  outrank this one and still call FreeRTOS. */
#define RTOS_BUTTON_IRQ_PRIORITY   (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY + 1U)

/** How long the contact gets to settle before the pin is read again. 30 ms
 *  is longer than a typical tactile switch bounces, and still far too short
 *  for a person to notice. Raise it if release bounce is ever reported as a
 *  press on your board. */
#define RTOS_BUTTON_SETTLE_MS      (30U)

/**
 * @brief  Create the semaphore, set the EXTI15_10 priority, and arm the
 *         Chapter 4 EXTI driver on PC13. Call before osKernelStart(), and
 *         after cycle_counter_init() if you want the latency figure.
 *
 *         The order inside matters and is fixed: semaphore first (the ISR
 *         gives it), priority second (a give at priority 0 would assert),
 *         and only then the EXTI line, which is what lets edges through.
 *
 * @return 0 on success, -1 if the semaphore could not be created.
 */
int rtos_button_init(void);

/**
 * @brief  Block the calling task until B1 is pressed, or until @p timeout.
 *
 *         The task uses no CPU while it waits. After an edge it sleeps for
 *         RTOS_BUTTON_SETTLE_MS more, so one call takes at least that long
 *         when it reports a press.
 *
 * @param  timeout  Longest wait in ticks; portMAX_DELAY waits forever,
 *                  0 only checks for an edge already pending.
 * @return 1 for a confirmed press, 0 for a timeout or an edge that turned
 *         out to be release bounce. Call it in a loop.
 */
int rtos_button_wait_press(TickType_t timeout);

/**
 * @brief  Time from the falling edge (in the ISR) to the moment the waiting
 *         task started running again, for the most recent edge, in
 *         microseconds of the 16 MHz HSI. It measures how quickly the
 *         scheduler handed the CPU to the button task.
 *
 *         Expect a few microseconds when the button task has the highest
 *         priority of all Ready tasks, and much longer when a more urgent
 *         task is busy: the figure is a direct readout of preemption.
 *
 * @return Latency of the last press in microseconds, 0 before the first.
 */
uint32_t rtos_button_wake_latency_us(void);

#ifdef __cplusplus
}
#endif

#endif /* RTOS_BUTTON_H */
