/**
 ******************************************************************************
 * @file    console.h
 * @author  Renato Soriano
 * @brief   Chapter 8 - one UART console shared safely by many tasks
 *
 * @target  STM32F446RE - Nucleo-F446RE (ARM Cortex-M4)
 * @board   USART2 on the ST-Link VCP (PA2/PA3), through uart_driver_dma
 *
 * @details The UART is one resource and every task wants to print. Exercise
 *          8.3a shows what happens when two tasks call uart2_write_string()
 *          at the same time: the scheduler switches tasks in the middle of a
 *          line and the characters interleave. This module is the fix,
 *          packaged so the later exercises can reuse it: every write takes a
 *          FreeRTOS mutex first, so one whole line goes out before the next
 *          task may start its own.
 *
 *          Why a mutex and not a binary semaphore: a mutex records which task
 *          holds it, and when a higher-priority task blocks on it, the holder
 *          temporarily inherits that priority. Exercise 8.3b shows why that
 *          matters.
 *
 *          Rules the module follows:
 *            - Create it once with console_init() before osKernelStart().
 *            - Call it from tasks only, never from an interrupt: a mutex
 *              cannot be taken in an ISR.
 *            - Before the scheduler starts there is only one thread of
 *              execution, so the functions skip the mutex and write directly.
 *            - All formatting happens inside the lock, in one shared buffer,
 *              so the C library's formatter never runs in two tasks at once.
 *
 *          Three ways to print, from cheapest to most CPU-friendly:
 *
 *            function             formats?  how the bytes go out
 *            console_write()      no        polled, the caller waits on TXE
 *            console_printf()     yes       polled, from the shared buffer
 *            console_write_dma()  no        DMA; the caller sleeps meanwhile
 *
 *          The polled forms keep the calling task Running for the whole line
 *          (about 87 us per character at 115200 baud), which is simple and
 *          fine for short status lines. The DMA form hands the bytes to the
 *          Chapter 7 transmit stream and lets the task block, which is what
 *          the capstone's Communication task uses for its long records.
 ******************************************************************************
 */

#ifndef CONSOLE_H
#define CONSOLE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "FreeRTOS.h"
#include <stdint.h>

/** Longest line console_printf() can build, terminator included. A line
 *  this long takes about 17 ms to send at 115200 baud, which is also the
 *  longest any other task can be kept waiting by one console_printf(). */
#define CONSOLE_LINE_MAX    (192U)

/**
 * @brief  Create the console mutex. USART2 must already be initialized.
 *
 *         The mutex is allocated from the FreeRTOS heap (heap_4 in this
 *         chapter), which is why this can fail: if TOTAL_HEAP_SIZE is too
 *         small, xSemaphoreCreateMutex() returns NULL and so does this. The
 *         caller checks the result and stops in Error_Handler().
 *
 * @return 0 on success, -1 if the FreeRTOS heap could not hold the mutex.
 */
int console_init(void);

/**
 * @brief  Send a whole string, holding the console for its full length.
 *
 *         The caller blocks (using no CPU) while another task holds the
 *         console, then sends its own string with the polled driver.
 *
 * @param  text  NUL-terminated string. NULL is ignored.
 * @return The time this call waited for another task to finish its own
 *         line, in ticks (1 tick = 1 ms in this chapter). Exercise 8.3a
 *         prints it, because waiting is the price of not interleaving.
 */
TickType_t console_write(const char *text);

/**
 * @brief  printf-style formatting into the console's buffer, then send.
 *
 *         The format attribute below lets the compiler check the arguments
 *         against the format string, exactly as it does for printf().
 *
 * @param  fmt  printf-style format string. NULL is ignored.
 * @note   Output longer than CONSOLE_LINE_MAX - 1 characters is truncated.
 */
void console_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/**
 * @brief  Send through the UART's transmit DMA (Chapter 7) and sleep, one
 *         tick at a time, until the stream reports it is done. The calling
 *         task blocks while the bytes go out, so the CPU is free for other
 *         tasks. The buffer is only read during this call.
 *
 *         Because the call does not return until the last byte has left,
 *         the caller may reuse or overwrite @p text as soon as it returns.
 *         It must, however, keep the buffer alive during the call: a
 *         static or global buffer is the safe choice, as the capstone does.
 *
 * @param  text  Bytes to send; need not be NUL-terminated.
 * @param  len   Number of bytes, 1 to 65535.
 * @return 0 on success, -1 on a bad argument or a DMA start failure.
 */
int console_write_dma(const char *text, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* CONSOLE_H */
