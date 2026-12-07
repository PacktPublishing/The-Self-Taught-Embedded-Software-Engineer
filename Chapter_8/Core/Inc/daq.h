/**
 ******************************************************************************
 * @file    daq.h
 * @author  Renato Soriano
 * @brief   Chapter 8 - Capstone: multi-sensor data acquisition system,
 *          shared definitions
 *
 * @target  STM32F446RE - Nucleo-F446RE (ARM Cortex-M4)
 *
 * @details The task layout, every message that travels between tasks, and
 *          the knobs a reader is invited to turn. The task bodies live in
 *          daq_tasks.c; main_Ex_8_6_Capstone_DAQ.c brings the hardware up
 *          and calls daq_start().
 *
 *          Data flow, one block every 100 ms:
 *
 *            TIM2 -> ADC1 -> DMA2 S0 --notify--> Sensor (4) --sample_q--> Proc (3)
 *                         BME280 (SPI2, blocking read) --'      |
 *                         ADXL345 (I2C1) ----------------'      |--record_q--> Comm (2) --> UART DMA
 *                                                               '--> LD2 + one-shot alarm timer
 *
 *            B1 --EXTI--> binary semaphore --> UI (5): threshold, hang test
 *            Sensor, Proc, Comm --alive bits--> event group --> Monitor (1)
 *                Monitor feeds the IWDG only when all three bits arrived
 *                within 1 s, and every 5 s prints stacks, heap, counters
 *            heartbeat timer (auto-reload, 500 ms) --> PA6
 *
 *          How the priorities were chosen (higher number, more urgent):
 *            UI (5)       a person is waiting; it wakes rarely and does
 *                         little (one console line, a few ms), so ranking
 *                         it first costs the others almost nothing
 *            Sensor (4)   paced by the hardware; must keep up with the
 *                         DMA, which overwrites each half buffer 100 ms
 *                         after filling it
 *            Proc (3)     cheap arithmetic; must not fall behind Sensor
 *            Comm (2)     slow (milliseconds per line) but can lag: the
 *                         record queue absorbs bursts
 *            Monitor (1)  lowest on purpose: if any task above it hogs the
 *                         CPU, the Monitor starves, stops feeding the
 *                         watchdog, and the board resets
 *          The pattern is "rate and urgency first, bulk work last", the
 *          same reasoning as Exercise 8.2 applied to a real system.
 ******************************************************************************
 */

#ifndef DAQ_H
#define DAQ_H

#ifdef __cplusplus
extern "C" {
#endif

#include "FreeRTOS.h"
#include "bme280_spi.h"
#include <stdint.h>

/* ---- Options ------------------------------------------------------------ */

/** 1: start the Chapter 4 independent watchdog and feed it only when every
 *  monitored task has reported in (Section 8.5, event groups). 0: no
 *  watchdog, the health check only prints. Once started, the IWDG cannot be
 *  stopped until the next reset. */
#define DAQ_USE_WATCHDOG          (1)

/** 1: create one extra task with a deliberately undersized stack (Section
 *  8.5). Its overflow lands in a painted guard area, so the system keeps
 *  running: FreeRTOS calls the vApplicationStackOverflowHook() that
 *  STM32CubeMX generated in freertos.c (put a breakpoint there), and the
 *  Monitor reports how far the overflow reached. Leave at 0 otherwise. */
#define DAQ_DEMO_STACK_OVERFLOW   (0)

/* ---- Task priorities: higher number, more urgent ----------------------- */
/* Written relative to tskIDLE_PRIORITY (0) so the ordering is explicit. All
 * five sit far below configMAX_PRIORITIES (56 in the .ioc). The timer
 * service task that runs the software timers' callbacks has priority 2
 * (TIMER_TASK_PRIORITY in the .ioc), the same as Comm. */
#define DAQ_PRIO_MONITOR          (tskIDLE_PRIORITY + 1U)
#define DAQ_PRIO_COMM             (tskIDLE_PRIORITY + 2U)
#define DAQ_PRIO_PROC             (tskIDLE_PRIORITY + 3U)
#define DAQ_PRIO_SENSOR           (tskIDLE_PRIORITY + 4U)
#define DAQ_PRIO_UI               (tskIDLE_PRIORITY + 5U)

/* ---- Stack depths, in words (4 bytes) ---------------------------------- */
/* xTaskCreate() takes the depth in words, not bytes: 384 words is 1536
 * bytes. The values were sized generously, then checked with the Monitor's
 * high-water report, which prints how much of each stack was never touched.
 * Leave at least a quarter unused; shrink only with measurements from the
 * board, never from a guess. Every byte here comes out of TOTAL_HEAP_SIZE. */
#define DAQ_STACK_SENSOR          (384U)    /* driver calls, BME280 compensation */
#define DAQ_STACK_PROC            (256U)    /* arithmetic only */
#define DAQ_STACK_COMM            (512U)    /* snprintf of a long line */
#define DAQ_STACK_UI              (320U)    /* console_printf() of a short line */
#define DAQ_STACK_MONITOR         (384U)    /* console_printf() in a loop */

/* ---- Timing ------------------------------------------------------------- */
#define DAQ_ADC_RATE_HZ           (1000UL)  /* TIM2 trigger, scans per second */
#define DAQ_SCANS_PER_BLOCK       (100U)    /* one block = one sample = 100 ms */
#define DAQ_HEALTH_PERIOD_MS      (1000U)   /* longest wait for all alive bits */
#define DAQ_ALARM_HOLD_MS         (1000U)   /* LD2 stays on this long after the last trip */
#define DAQ_MONITOR_PERIOD_MS     (5000U)   /* health report interval */
#define DAQ_LONG_PRESS_MS         (2000U)   /* B1 held this long: hang test */

/* ---- Queues ------------------------------------------------------------- */
/* Depth = how many messages may wait between producer and consumer. Sensor
 * to Proc needs little slack, because Proc is fast and outranks everything
 * downstream. Proc to Comm gets more, because Comm is slow and lowest in
 * the pipeline: 8 records is 800 ms of output it can fall behind by before
 * records start being dropped and counted. Each queue's storage comes from
 * the FreeRTOS heap: depth times sizeof(message). */
#define DAQ_SAMPLE_QUEUE_DEPTH    (4U)
#define DAQ_RECORD_QUEUE_DEPTH    (8U)

/* ---- Event-group bits: each monitored task sets its bit once per cycle -- */
/* An event group is a set of flag bits that tasks can set and wait on in
 * combination. The Monitor waits for ALL of DAQ_ALIVE_ALL: one call, one
 * timeout, three conditions, which is what a single semaphore cannot do.
 * The UI task is not monitored: it legitimately sleeps until someone
 * presses B1, so a missing bit from it would mean nothing. */
#define DAQ_ALIVE_SENSOR          (1UL << 0)
#define DAQ_ALIVE_PROC            (1UL << 1)
#define DAQ_ALIVE_COMM            (1UL << 2)
#define DAQ_ALIVE_ALL             (DAQ_ALIVE_SENSOR | DAQ_ALIVE_PROC | DAQ_ALIVE_COMM)

/* ---- Messages ----------------------------------------------------------- */
/* FreeRTOS queues copy messages by value: xQueueSend() copies the whole
 * struct into the queue's storage, and xQueueReceive() copies it out
 * again. The sender may reuse its local variable at once, and no pointer
 * into a task's stack ever crosses to another task. The cost is the copy:
 * a record is well under 100 bytes, which at 16 MHz takes microseconds,
 * nothing against the 100 ms cycle. */

/** Sensor task -> processing task: one acquisition cycle. */
typedef struct
{
    uint32_t         seq;          /* cycle number, 1, 2, 3, ... */
    TickType_t       tick;         /* RTOS tick when the cycle started (1 ms) */
    uint32_t         pot_mv;       /* potentiometer on PA0, block average, mV */
    uint32_t         vdda_mv;      /* supply measured through VREFINT, mV */
    int32_t          die_c100;     /* die temperature, hundredths of a degC */
    bme280_reading_t env;          /* the full T/P/H record from Chapter 6 */
    int32_t          ax_mg;        /* ADXL345 X axis, milli-g */
    int32_t          ay_mg;        /* ADXL345 Y axis, milli-g */
    int32_t          az_mg;        /* ADXL345 Z axis, milli-g (about +1000 flat) */
    uint8_t          env_ok;       /* 0: BME280 absent or read failed */
    uint8_t          motion_ok;    /* 0: ADXL345 absent or read failed */
} daq_sample_t;

/** Processing task -> communication task: one sample plus its verdict. */
typedef struct
{
    daq_sample_t s;                /* the raw sample, unchanged */
    int32_t      motion_mg;        /* |ax| + |ay| + |az - 1000|, as in Chapter 6 */
    int32_t      filt_mg;          /* exponential moving average, alpha 1/8    */
    int32_t      threshold_mg;     /* threshold in force for this record */
    uint8_t      alarm;            /* 1: filt_mg at or above threshold_mg */
} daq_record_t;

/** What main() found when it brought the sensors up. A sensor marked 0 is
 *  skipped by the Sensor task and printed as "--" by the Comm task. */
typedef struct
{
    uint8_t bme280_ok;             /* 1: BME280 answered with its chip ID */
    uint8_t adxl345_ok;            /* 1: ADXL345 answered with its device ID */
} daq_hw_status_t;

/**
 * @brief  Create every queue, timer, event group, and task of the capstone.
 *         Call once, after the drivers are initialized and before
 *         osKernelStart().
 *
 *         Everything is created up front and never deleted, so all heap use
 *         happens here, before the scheduler starts. If the heap is too
 *         small, the failure shows up at startup, not hours later.
 *
 * @param  hw  Which sensors main() found; copied, so it may be a local.
 * @return 0 on success, -1 if the FreeRTOS heap ran out or @p hw is NULL.
 */
int daq_start(const daq_hw_status_t *hw);

#ifdef __cplusplus
}
#endif

#endif /* DAQ_H */
