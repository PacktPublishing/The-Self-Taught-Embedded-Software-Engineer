/**
 ******************************************************************************
 * @file    daq_tasks.c
 * @author  Renato Soriano
 * @brief   Chapter 8 - Capstone: multi-sensor data acquisition system,
 *          tasks, timers, and the objects that connect them
 *
 * @target  STM32F446RE - Nucleo-F446RE (ARM Cortex-M4)
 * @board   BME280 on SPI2 (PB12-PB15), ADXL345 on I2C1 (PB8/PB9) with
 *          4.7 kohm pull-ups, potentiometer on PA0, LD2 on PA5, B1 on PC13.
 *          Optional heartbeat LED on PA6 (330 ohm to GND), as in 8.1.
 *
 * @details Pure integration: every driver below is the Chapter 4 to 7
 *          version, unchanged. What this file adds is the structure an RTOS
 *          makes possible:
 *
 *          Sensor task (priority 4)
 *              Woken by a task notification from the ADC's DMA interrupt,
 *              once per 100-scan block, so the TIM2 trigger of Chapter 7 is
 *              the clock of the whole system. Averages the analog block,
 *              then calls bme280_read_all(), the blocking read Chapter 6
 *              kept on purpose, and the ADXL345. Inside an RTOS that call is
 *              acceptable again for one reason: while it polls the sensor for
 *              about 10 ms (the driver's BME280_CONVERSION_TIME_MS guard,
 *              then the status bit), any higher-priority task still
 *              preempts it. The UI task proves it on every B1 press by
 *              printing how quickly it woke. The cost has not gone away,
 *              though: the poll still burns the CPU, and every task below
 *              priority 4 waits for it. The Monitor prints how long the read
 *              takes.
 *          Processing task (3)
 *              The Chapter 6 pipeline stages: motion figure, exponential
 *              moving average, threshold, LD2. A one-shot software timer
 *              holds LD2 on for 1 s after the last trip; every trip restarts
 *              it with xTimerReset().
 *          Communication task (2)
 *              Formats each record and sends it with the UART's transmit DMA
 *              (Chapter 7). It sleeps while the bytes go out.
 *          UI task (5)
 *              B1 through the binary semaphore of Exercise 8.3a. A short
 *              press steps the threshold; holding B1 for 2 s makes the
 *              Communication task hang on purpose.
 *          Monitor task (1)
 *              The watchdog supervisor. It waits on an event group for all
 *              three pipeline tasks to set their "alive" bit, feeds the
 *              Chapter 4 IWDG only when they all have, and every 5 s prints
 *              stack high-water marks, heap use, and every loss counter.
 *              Running it at the lowest priority is deliberate: if any task
 *              above it monopolized the CPU, the feeding would stop too.
 *
 *          Two software timers run in the FreeRTOS timer task: the one-shot
 *          alarm hold, and an auto-reload heartbeat that toggles PA6 every
 *          500 ms. Their callbacks run in that task's context, so they must
 *          be short and must never block.
 *
 *          Every kernel object this file uses, and who talks to whom:
 *
 *            object          kind               from          to
 *            (notification)  task notification  DMA2 S0 ISR   Sensor
 *            s_sample_q      queue, depth 4     Sensor        Proc
 *            s_record_q      queue, depth 8     Proc          Comm
 *            s_health        event group        Sensor, Proc, Comm -> Monitor
 *            console mutex   mutex (console.c)  UI, Comm, Monitor
 *            B1 semaphore    binary semaphore   EXTI ISR      UI
 *            s_alarm_timer   one-shot timer     Proc restarts it; turns LD2 off
 *            s_beat_timer    auto-reload timer  toggles PA6
 *
 *          Rule for the plain shared variables further down: each has
 *          exactly one writer, is 32 bits or smaller, and is volatile. On the
 *          Cortex-M4 a single aligned load or store of that size cannot be
 *          torn, so a reader always sees either the old or the new value.
 *          Anything that needs more than one variable to stay consistent
 *          travels in a queue message instead.
 ******************************************************************************
 */

#include "daq.h"
#include "task.h"
#include "queue.h"
#include "timers.h"
#include "event_groups.h"
#include "main.h"
#include "gpio_driver.h"
#include "adc_driver.h"
#include "dma_driver.h"
#include "adxl345_i2c.h"
#include "iwdg_driver.h"
#include "console.h"
#include "rtos_button.h"
#include "cycle_counter.h"
#include <stdarg.h>
#include <stdio.h>
#include <stddef.h>

#define LED_PORT            GPIOA
#define LED_PIN             (5U)        /* LD2: alarm                       */
#define BEAT_PORT           GPIOA
#define BEAT_PIN            (6U)        /* optional heartbeat LED           */
#define BTN_PORT            GPIOC
#define BTN_PIN             (13U)       /* B1, active low                   */

/* ADC buffer geometry, the Chapter 7 Exercise 7.4b layout. One scan converts
 * three channels (pot, VREFINT, temperature), one block is 100 scans, and
 * the circular DMA buffer holds two blocks, so the CPU reads one half while
 * the DMA fills the other. */
#define CHANNELS            (3U)
#define BLOCK_SAMPLES       (DAQ_SCANS_PER_BLOCK * CHANNELS)    /* 300 values */
#define BUFFER_SAMPLES      (2U * BLOCK_SAMPLES)                /* 600 values */

/* DMA2 Stream 0 calls vTaskNotifyGiveFromISR(), so it must sit at or below
 * the FreeRTOS syscall boundary (numerically 5 or more). 6, as in 8.4. */
#define ADC_DMA_IRQ_PRIORITY  (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY + 1U)

#define HEARTBEAT_MS        (500U)      /* PA6 toggle period, auto-reload    */
#define LINE_MAX            (224U)      /* longest record line, NUL included */

/* Trip levels the UI cycles through, the same presets as Chapter 6. */
static const int32_t k_thresholds_mg[] = { 300, 600, 1000, 1500 };
#define NUM_THRESHOLDS      (sizeof(k_thresholds_mg) / sizeof(k_thresholds_mg[0]))

/* ---- Objects ------------------------------------------------------------ */
/* The handles below are written once, in daq_start(), before the scheduler
 * starts, and only read afterwards, so they need no protection. The task
 * handles exist for two reasons: the ISR needs the Sensor task's handle to
 * notify it, and the Monitor needs all of them to read stack high-water
 * marks. */
static uint16_t           s_adc_buf[BUFFER_SAMPLES];    /* written by DMA forever */
static QueueHandle_t      s_sample_q     = NULL;        /* Sensor -> Proc         */
static QueueHandle_t      s_record_q     = NULL;        /* Proc -> Comm           */
static EventGroupHandle_t s_health       = NULL;        /* alive bits -> Monitor  */
static TimerHandle_t      s_alarm_timer  = NULL;        /* one-shot LD2 hold      */
static TimerHandle_t      s_beat_timer   = NULL;        /* auto-reload heartbeat  */
static TaskHandle_t       s_sensor_task  = NULL;
static TaskHandle_t       s_proc_task    = NULL;
static TaskHandle_t       s_comm_task    = NULL;
static TaskHandle_t       s_ui_task      = NULL;
static TaskHandle_t       s_monitor_task = NULL;
static daq_hw_status_t    s_hw           = { 0U, 0U };  /* copy of main()'s findings */

/* ---- State shared across tasks: one writer each, 32-bit or smaller ------ */
static volatile uint8_t  s_adc_half        = 0U;   /* DMA ISR -> Sensor: which
                                                      half is complete (0/1) */
static volatile int32_t  s_threshold_mg    = 300;  /* UI -> Proc: trip level  */
static volatile uint8_t  s_hang_request    = 0U;   /* UI -> Comm: 1 = hang    */
/* PA6 level the heartbeat callback drives next. Only the timer task touches
 * it, so it needs no volatile and no lock. */
static uint8_t           s_beat_level      = 0U;

/* ---- Counters, printed by the Monitor ----------------------------------- */
/* Each counter is incremented by exactly one task (or one ISR) and read by
 * the Monitor. A count that only ever goes up, with one writer, needs no
 * lock: the Monitor may print a value one cycle old, never a corrupt one.
 * In a healthy run every counter here except the two BME280 timings stays
 * at 0, which is the first thing to check in the Monitor's report. */
static volatile uint32_t s_sample_drops    = 0U;   /* Sensor: sample_q full    */
static volatile uint32_t s_record_drops    = 0U;   /* Proc: record_q full      */
static volatile uint32_t s_late_blocks     = 0U;   /* Sensor: blocks missed    */
static volatile uint32_t s_adc_timeouts    = 0U;   /* Sensor: no block in 500 ms */
static volatile uint32_t s_dma_errors      = 0U;   /* ISR: DMA transfer errors */
static volatile uint32_t s_env_errors      = 0U;   /* Sensor: BME280 failures  */
static volatile uint32_t s_motion_errors   = 0U;   /* Sensor: ADXL345 failures */
static volatile uint32_t s_health_misses   = 0U;   /* Monitor: failed checks   */
static volatile uint32_t s_bme_us_last     = 0U;   /* Sensor: last read, us    */
static volatile uint32_t s_bme_us_worst    = 0U;   /* Sensor: longest read, us */

/* =========================================================================
 * Helpers
 * ========================================================================= */

/* -------------------------------------------------------------------------
 * daq_now_ms
 *
 * Millisecond clock for the BME280 driver's conversion deadline, built on
 * the RTOS tick (portTICK_PERIOD_MS is 1 at TICK_RATE_HZ = 1000). Chapter 6
 * fed the same driver from the super-loop's tick; the driver neither knows
 * nor cares which. Resolution is one tick, so a 10 ms guard lasts between
 * 9 and 10 ms of real time.
 * ------------------------------------------------------------------------- */
static uint32_t daq_now_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

/* -------------------------------------------------------------------------
 * iabs32
 *
 * Absolute value for the motion figure. Accelerations here stay within a
 * few thousand milli-g, so the one value that cannot be negated, INT32_MIN,
 * never occurs.
 * ------------------------------------------------------------------------- */
static int32_t iabs32(int32_t v)
{
    return (v < 0) ? -v : v;
}

/* -------------------------------------------------------------------------
 * append
 *
 * Append to a line without ever writing past its end. vsnprintf() formats
 * into the space left after the first @p used characters; the return value
 * is the new length, clamped to size - 1 when the text was cut short, so
 * calls can be chained and the line is always NUL-terminated.
 *
 * buf   line buffer
 * size  total size of buf, terminator included
 * used  characters already in buf
 * fmt   printf-style format, checked by the compiler (format attribute)
 * ------------------------------------------------------------------------- */
static size_t append(char *buf, size_t size, size_t used, const char *fmt, ...)
    __attribute__((format(printf, 4, 5)));

static size_t append(char *buf, size_t size, size_t used, const char *fmt, ...)
{
    if (used >= size)
    {
        return used;
    }
    va_list args;
    va_start(args, fmt);
    const int n = vsnprintf(&buf[used], size - used, fmt, args);
    va_end(args);
    if (n < 0)
    {
        return used;
    }
    const size_t total = used + (size_t)n;
    return (total < size) ? total : (size - 1U);
}

/* =========================================================================
 * ISR: DMA2 Stream 0 (ADC1). Interrupt context, priority 6.
 *
 * Called by the Chapter 7 DMA driver at half transfer (first block ready)
 * and at transfer complete (second block ready). It does no arithmetic at
 * all: it records which half is ready and wakes the Sensor task. Keeping
 * the ISR this short is what keeps the interrupt latency of everything
 * else in the system low.
 *
 * events  bit mask of DMA_EVT_* flags from dma_driver.h
 * ========================================================================= */
static void on_adc_block(uint32_t events)
{
    if ((events & (DMA_EVT_HALF | DMA_EVT_COMPLETE)) != 0U)
    {
        BaseType_t woken = pdFALSE;
        s_adc_half = ((events & DMA_EVT_COMPLETE) != 0U) ? 1U : 0U;

        /* A task notification used as a lightweight semaphore: each call adds
         * one to the Sensor task's notification value. No kernel object is
         * needed, which makes it the cheapest ISR-to-task signal there is. */
        vTaskNotifyGiveFromISR(s_sensor_task, &woken);
        portYIELD_FROM_ISR(woken);
    }
    if ((events & (DMA_EVT_XFER_ERR | DMA_EVT_DIRECT_ERR)) != 0U)
    {
        s_dma_errors++;
    }
}

/* =========================================================================
 * Timer callbacks: run in the FreeRTOS timer task. Short, never blocking.
 *
 * Software timers are not interrupts. When a timer expires, the timer
 * service task (priority 2, created by the kernel) calls its callback as an
 * ordinary function. Every callback shares that one task and its stack, so
 * a callback that blocked would delay every other timer in the system.
 * ========================================================================= */

/* One-shot alarm hold: fires DAQ_ALARM_HOLD_MS after the LAST xTimerReset()
 * from the Proc task. While trips keep arriving, each reset pushes the
 * expiry further out, so LD2 stays on; one quiet second turns it off. */
static void alarm_off(TimerHandle_t timer)
{
    (void)timer;
    gpio_write_pin(LED_PORT, LED_PIN, GP_LOW);
}

/* Auto-reload heartbeat: runs every HEARTBEAT_MS for as long as the
 * scheduler runs, with no task of its own. If PA6 stops blinking, the timer
 * task, and very likely the whole scheduler, has stopped.
 *
 * It drives the pin through gpio_write_pin(), not gpio_toggle_pin(). The
 * Chapter 4 toggle is a read-modify-write of GPIOA->ODR, which is only safe
 * when one context owns the whole port. Here the Proc task (priority 3)
 * also writes GPIOA, for LD2, and can preempt this callback between the read
 * and the write; the write would then put back LD2's old level. A write
 * through BSRR touches only PA6, so the two can never interfere. */
static void heartbeat(TimerHandle_t timer)
{
    (void)timer;
    s_beat_level = (s_beat_level != 0U) ? (uint8_t)0U : (uint8_t)1U;
    gpio_write_pin(BEAT_PORT, BEAT_PIN, (s_beat_level != 0U) ? GP_HIGH : GP_LOW);
}

/* =========================================================================
 * Sensor task (priority 4)
 *
 * One pass per ADC block (100 ms): wait for the DMA notification, average
 * the block that just completed, read the two sensors, and queue the
 * result. It never waits on the queue: if Proc has fallen behind and the
 * queue is full, the sample is counted as dropped and the task moves on,
 * because the hardware will not wait for it either.
 *
 * argument  unused (NULL from xTaskCreate)
 * ========================================================================= */
static void sensor_task(void *argument)
{
    (void)argument;

    /* The Chapter 7 sampling chain, started from inside the task so the
     * first notification arrives with the scheduler already running. If
     * it were started in main(), the first DMA interrupt could fire before
     * this task existed and would notify a NULL handle. */
    (void)adc1_init();
    adc1_enable_internal_channels();
    const adc_channel_cfg_t seq[CHANNELS] = {
        { ADC_CH_POT,     ADC_SMP_84  },
        { ADC_CH_VREFINT, ADC_SMP_480 },
        { ADC_CH_TEMP,    ADC_SMP_480 }
    };
    (void)adc1_set_sequence(seq, CHANNELS);

    /* Priority before start: the first half-transfer interrupt arrives
     * 50 ms after adc1_start_timer_dma(), and it calls a FromISR function. */
    NVIC_SetPriority(DMA2_Stream0_IRQn, ADC_DMA_IRQ_PRIORITY);
    if (adc1_start_timer_dma(s_adc_buf, (uint16_t)BUFFER_SAMPLES, DAQ_ADC_RATE_HZ,
                             1U, on_adc_block) != ADC_OK)
    {
        Error_Handler();
    }

    uint32_t seq_no = 0U;
    for (;;)
    {
        /* Sleep until the DMA ISR notifies. pdTRUE clears the notification
         * count on exit and returns what it was: normally 1. More than 1
         * means blocks completed while this task was still busy with an
         * earlier one, so it is behind by (count - 1) blocks. 0 means 500
         * ms passed with no block at all: the ADC chain has stopped. */
        const uint32_t pending = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500U));
        if (pending == 0U)
        {
            s_adc_timeouts++;
            continue;
        }
        if (pending > 1U)
        {
            s_late_blocks += pending - 1U;
        }

        daq_sample_t s;
        seq_no++;
        s.seq  = seq_no;
        s.tick = xTaskGetTickCount();

        /* Analog block first: the DMA overwrites this half in 100 ms.
         * The compiler barrier stops the compiler from moving reads of
         * s_adc_buf (written by hardware, not by C code) above the point
         * where the notification said the block was ready. */
        __COMPILER_BARRIER();
        const uint32_t base = (uint32_t)s_adc_half * BLOCK_SAMPLES;
        uint32_t sum_pot = 0U;
        uint32_t sum_ref = 0U;
        uint32_t sum_ts  = 0U;
        for (uint32_t i = 0U; i < DAQ_SCANS_PER_BLOCK; i++)
        {
            const uint32_t k = base + (i * CHANNELS);
            sum_pot += s_adc_buf[k];
            sum_ref += s_adc_buf[k + 1U];
            sum_ts  += s_adc_buf[k + 2U];
        }
        /* Same conversions as Chapter 7: VDDA from the factory VREFINT
         * calibration, then the pot and the die temperature scaled by the
         * measured VDDA rather than an assumed 3.3 V. */
        s.vdda_mv  = adc1_vdda_mv((uint16_t)(sum_ref / DAQ_SCANS_PER_BLOCK));
        s.pot_mv   = adc1_raw_to_mv((uint16_t)(sum_pot / DAQ_SCANS_PER_BLOCK), s.vdda_mv);
        s.die_c100 = adc1_temp_centi_c((uint16_t)(sum_ts / DAQ_SCANS_PER_BLOCK), s.vdda_mv);

        /* The blocking read: about 10 ms of polling, not sleeping. The UI
         * task (priority 5) still preempts it; every task below priority 4
         * waits until it returns. The Monitor prints how long it took. */
        s.env_ok = 0U;
        if (s_hw.bme280_ok != 0U)
        {
            const uint32_t t0 = cycle_counter_now();
            s.env_ok = (bme280_read_all(&s.env) == 0) ? 1U : 0U;
            s_bme_us_last = cycle_counter_elapsed_us(t0);
            if (s_bme_us_last > s_bme_us_worst)
            {
                s_bme_us_worst = s_bme_us_last;
            }
            if (s.env_ok == 0U)
            {
                s_env_errors++;
            }
        }

        s.motion_ok = 0U;
        if (s_hw.adxl345_ok != 0U)
        {
            s.motion_ok = (adxl345_read_mg(&s.ax_mg, &s.ay_mg, &s.az_mg) == ADXL_OK) ? 1U : 0U;
            if (s.motion_ok == 0U)
            {
                s_motion_errors++;
            }
        }

        /* Copy the sample into the queue. Timeout 0: never wait. */
        if (xQueueSend(s_sample_q, &s, 0U) != pdPASS)
        {
            s_sample_drops++;
        }

        /* "I completed a cycle." The Monitor needs this bit, plus Proc's and
         * Comm's, within each health period, or it stops feeding the IWDG. */
        (void)xEventGroupSetBits(s_health, DAQ_ALIVE_SENSOR);
    }
}

/* =========================================================================
 * Processing task (priority 3)
 *
 * Turns each sample into a record with a verdict. It blocks on the sample
 * queue with no timeout, so it runs exactly once per sample and uses no CPU
 * in between. The filter state lives in a local variable: only this task
 * ever sees it, so it needs no protection.
 *
 * argument  unused
 * ========================================================================= */
static void proc_task(void *argument)
{
    (void)argument;
    int32_t filt = 0;           /* EMA of the motion figure, milli-g */

    for (;;)
    {
        daq_record_t r;

        /* Receive straight into the record's sample field: the queue copies
         * the message out, so there is no intermediate copy to make. */
        if (xQueueReceive(s_sample_q, &r.s, portMAX_DELAY) != pdPASS)
        {
            continue;
        }

        r.motion_mg = 0;
        if (r.s.motion_ok != 0U)
        {
            /* Distance from "flat and still" (0, 0, +1000 mg), then the
             * Chapter 6 EMA: filt += (raw - filt) / 8. */
            r.motion_mg = iabs32(r.s.ax_mg) + iabs32(r.s.ay_mg) + iabs32(r.s.az_mg - 1000);

            /* The Chapter 6 EMA with alpha = 1/8: >> 3 divides by 8. The
             * division truncates, so the average settles up to 7 mg below a
             * steady input, which is nothing against thresholds of 300 mg
             * and up. Shifting a negative value right is implementation-
             * defined in C; GCC shifts arithmetically, so it still divides. */
            filt += (r.motion_mg - filt) >> 3;
        }
        r.filt_mg      = filt;
        r.threshold_mg = s_threshold_mg;        /* one read of the UI's value */
        r.alarm        = ((r.s.motion_ok != 0U) && (filt >= r.threshold_mg)) ? 1U : 0U;

        if (r.alarm != 0U)
        {
            gpio_write_pin(LED_PORT, LED_PIN, GP_HIGH);

            /* Restart the 1 s hold. xTimerReset() does not touch the timer
             * directly: it posts a command to the timer task's queue. The
             * 0 means "do not wait if that queue is full"; with 10 slots and
             * one command per 100 ms it never is. */
            (void)xTimerReset(s_alarm_timer, 0U);
        }

        /* Same never-wait policy as the Sensor task: a full record queue
         * means Comm is behind, and the record is counted, not queued. */
        if (xQueueSend(s_record_q, &r, 0U) != pdPASS)
        {
            s_record_drops++;
        }
        (void)xEventGroupSetBits(s_health, DAQ_ALIVE_PROC);
    }
}

/* =========================================================================
 * Communication task (priority 2)
 * ========================================================================= */
/* -------------------------------------------------------------------------
 * format_record
 *
 * Builds one text line from a record, piece by piece with append(), so a
 * missing sensor can print "--" without a second format string for every
 * combination. Integer arithmetic only: newlib-nano's printf has no %f
 * unless float support is linked in, and fixed-point values (hundredths of
 * a degree, Pa, 1/1024 % RH) print exactly with / and %.
 *
 * buf   destination line
 * size  size of buf
 * r     record to print
 * Returns the line length, excluding the terminator.
 * ------------------------------------------------------------------------- */
static size_t format_record(char *buf, size_t size, const daq_record_t *r)
{
    const daq_sample_t *s = &r->s;
    size_t n = append(buf, size, 0U, "#%5lu t=%6lu |",
                      (unsigned long)s->seq, (unsigned long)s->tick);

    if (s->env_ok != 0U)
    {
        const uint32_t t = (uint32_t)iabs32(s->env.temperature_c100);
        n = append(buf, size, n, " T %s%lu.%02lu C  P %lu.%02lu hPa  RH %lu.%02lu %% |",
                   (s->env.temperature_c100 < 0) ? "-" : "",
                   (unsigned long)(t / 100U), (unsigned long)(t % 100U),
                   (unsigned long)(s->env.pressure_pa / 100U),
                   (unsigned long)(s->env.pressure_pa % 100U),
                   (unsigned long)(s->env.humidity_rh_1024 / 1024U),
                   (unsigned long)(((s->env.humidity_rh_1024 % 1024U) * 100U) / 1024U));
    }
    else
    {
        n = append(buf, size, n, " T --  P --  RH -- |");
    }

    if (s->motion_ok != 0U)
    {
        n = append(buf, size, n, " acc %5ld %5ld %5ld mg  motion %5ld avg %5ld thr %4ld%s |",
                   (long)s->ax_mg, (long)s->ay_mg, (long)s->az_mg,
                   (long)r->motion_mg, (long)r->filt_mg, (long)r->threshold_mg,
                   (r->alarm != 0U) ? " TRIP" : "");
    }
    else
    {
        n = append(buf, size, n, " acc -- |");
    }

    const uint32_t d = (uint32_t)iabs32(s->die_c100);
    n = append(buf, size, n, " pot %4lu mV  die %s%lu.%02lu C\r\n",
               (unsigned long)s->pot_mv, (s->die_c100 < 0) ? "-" : "",
               (unsigned long)(d / 100U), (unsigned long)(d % 100U));
    return n;
}

/* -------------------------------------------------------------------------
 * comm_task
 *
 * The slowest stage, so it has the lowest priority in the pipeline. While
 * the DMA sends a line (about 12 ms for a full record at 115200 baud) the
 * task sleeps inside console_write_dma() and the CPU goes to whoever needs
 * it.
 *
 * argument  unused
 * ------------------------------------------------------------------------- */
static void comm_task(void *argument)
{
    (void)argument;

    /* static: read by the DMA during the send. A local array would also
     * work, because console_write_dma() does not return until the transfer
     * is done, but a static buffer keeps 224 bytes off this task's stack. */
    static char line[LINE_MAX];

    for (;;)
    {
        daq_record_t r;
        if (xQueueReceive(s_record_q, &r, portMAX_DELAY) != pdPASS)
        {
            continue;
        }

        if (s_hang_request != 0U)
        {
            /* The hang test. Suspending itself, at a point where it holds
             * nothing, stands in for a task stuck forever on a bug. Its alive
             * bit stops arriving, and the Monitor stops feeding the IWDG. */
            vTaskSuspend(NULL);
        }

        const size_t n = format_record(line, sizeof(line), &r);
        (void)console_write_dma(line, (uint16_t)n);
        (void)xEventGroupSetBits(s_health, DAQ_ALIVE_COMM);
    }
}

/* =========================================================================
 * UI task (priority 5)
 *
 * The most urgent task and the least busy one: it sleeps on the B1
 * semaphore until someone presses the button. Its high priority is what
 * makes the latency it prints small even while the Sensor task is in the
 * middle of a BME280 read.
 *
 * argument  unused
 * ========================================================================= */
static void ui_task(void *argument)
{
    (void)argument;
    uint32_t index = 0U;        /* position in k_thresholds_mg */

    for (;;)
    {
        if (rtos_button_wait_press(portMAX_DELAY) == 0)
        {
            continue;
        }
        const uint32_t latency_us = rtos_button_wake_latency_us();

        /* Short press or long hold? Sleep in 50 ms steps while it is held. */
        uint32_t held_ms = RTOS_BUTTON_SETTLE_MS;
        while ((gpio_read_pin(BTN_PORT, BTN_PIN) == GP_LOW) && (held_ms < DAQ_LONG_PRESS_MS))
        {
            vTaskDelay(pdMS_TO_TICKS(50U));
            held_ms += 50U;
        }

        if (held_ms >= DAQ_LONG_PRESS_MS)
        {
            console_printf("[UI] B1 held %lu ms: the Comm task will now hang.%s\r\n",
                           (unsigned long)held_ms,
                           (DAQ_USE_WATCHDOG != 0) ? " Expect a watchdog reset in about 2 s (up to 4 s)." : "");
            s_hang_request = 1U;        /* Comm checks it on its next record */
        }
        else
        {
            /* Next preset, wrapping around. Proc picks the new value up on
             * its next record; one aligned 32-bit store, nothing to lock. */
            index = (index + 1U) % NUM_THRESHOLDS;
            s_threshold_mg = k_thresholds_mg[index];
            console_printf("[UI] B1 handled %lu us after the edge. Threshold now %ld mg\r\n",
                           (unsigned long)latency_us, (long)s_threshold_mg);
        }
    }
}

#if (DAQ_DEMO_STACK_OVERFLOW != 0)
/* =========================================================================
 * Greedy task: a 600-byte local array in a 512-byte stack.
 *
 * A real overflow writes over whatever lies below the stack, and in the
 * FreeRTOS heap that is another task's memory. To overflow on purpose
 * without wrecking the system, Greedy gets a stack we own: a static array
 * created with xTaskCreateStatic(), whose lower GREEDY_GUARD_WORDS are not
 * given to FreeRTOS at all. They are painted with the Chapter 7 pattern
 * and catch the overflow instead of a neighbor.
 *
 * Two independent detectors then see the same event:
 *   - FreeRTOS (CHECK_FOR_STACK_OVERFLOW = Option2) finds its 0xA5 fill
 *     at the bottom of Greedy's stack overwritten at the next context
 *     switch and calls vApplicationStackOverflowHook(). STM32CubeMX
 *     generated that hook, empty, in freertos.c: put a breakpoint inside it
 *     and the debugger stops there with Greedy's name in pcTaskName.
 *   - The Monitor reports Greedy's high-water mark (0 bytes never used)
 *     and how many guard bytes no longer hold the paint, which is how far
 *     the overflow reached.
 * Detection, not prevention, exactly as with Chapter 7's canary: by the
 * time either detector runs, the bytes are already written.
 * ========================================================================= */
#define GREEDY_STACK_WORDS  (128U)        /* 512 bytes: too small on purpose */
#define GREEDY_GUARD_WORDS  (128U)        /* 512 bytes of catch area below it */
#define GREEDY_GUARD_PAINT  (0xC5C5C5C5UL) /* Chapter 7's stack paint word   */

/* Guard first, stack above it: the stack grows down, so an overflow runs
 * from s_greedy_mem[GREEDY_GUARD_WORDS] into the guard. */
static StackType_t  s_greedy_mem[GREEDY_GUARD_WORDS + GREEDY_STACK_WORDS];
static StaticTask_t s_greedy_tcb;            /* control block, also ours */
static TaskHandle_t s_greedy_task = NULL;

/* -------------------------------------------------------------------------
 * greedy_guard_bytes_used
 *
 * Counts guard words that no longer hold the paint, from the top of the
 * guard down, the same scan as Chapter 7's stack_peak_bytes().
 * Returns the overflow depth in bytes.
 * ------------------------------------------------------------------------- */
static uint32_t greedy_guard_bytes_used(void)
{
    uint32_t i = 0U;
    while ((i < GREEDY_GUARD_WORDS) && (s_greedy_mem[i] == GREEDY_GUARD_PAINT))
    {
        i++;
    }
    return (GREEDY_GUARD_WORDS - i) * (uint32_t)sizeof(StackType_t);
}

static void greedy_task(void *argument)
{
    (void)argument;
    for (;;)
    {
        volatile uint8_t big[600];
        for (uint32_t i = 0U; i < sizeof(big); i++)
        {
            big[i] = (uint8_t)i;
        }
        vTaskDelay(pdMS_TO_TICKS(100U));
    }
}
#endif

/* =========================================================================
 * Monitor task (priority 1): watchdog supervisor and health report
 * ========================================================================= */
/* One row of the stack report. The handle is stored by address because the
 * table is a static const built at compile time, before daq_start() has
 * filled in the handles; dereferencing at report time picks up the real
 * values. */
typedef struct
{
    const TaskHandle_t *handle;         /* address of the task's handle  */
    const char         *name;           /* label for the report          */
    uint32_t            depth_words;    /* stack depth given at creation */
} watched_task_t;

/* -------------------------------------------------------------------------
 * monitor_report
 *
 * Prints heap, per-task stack margins, and every loss counter. Read it as a
 * health check: heap "free" should never change between reports (nothing
 * allocates after startup), every stack should keep a margin, and every
 * counter except the BME280 timings should be 0. "Lowest ever" sits below
 * "free" and stays there: that gap is the generated defaultTask, which held
 * its 512-byte stack and its control block (plus 8 bytes of heap
 * bookkeeping for each) until it deleted itself at startup (see
 * main_Ex_8_6_Capstone_DAQ.c, USER CODE BEGIN 5).
 * ------------------------------------------------------------------------- */
static void monitor_report(void)
{
    static const watched_task_t k_tasks[] = {
        { &s_ui_task,      "UI",      DAQ_STACK_UI      },
        { &s_sensor_task,  "Sensor",  DAQ_STACK_SENSOR  },
        { &s_proc_task,    "Proc",    DAQ_STACK_PROC    },
        { &s_comm_task,    "Comm",    DAQ_STACK_COMM    },
        { &s_monitor_task, "Monitor", DAQ_STACK_MONITOR },
    };

    /* One console_printf() per line: each one takes and gives the console
     * mutex, so the Comm task (higher priority) can slip its record lines
     * in between instead of waiting for the whole report. */
    console_printf("[Monitor] t=%lu ms  heap free %u B, lowest ever %u B\r\n",
                   (unsigned long)xTaskGetTickCount(),
                   (unsigned)xPortGetFreeHeapSize(),
                   (unsigned)xPortGetMinimumEverFreeHeapSize());

    for (uint32_t i = 0U; i < (sizeof(k_tasks) / sizeof(k_tasks[0])); i++)
    {
        /* Words that were never written since the task started: FreeRTOS
         * filled the stack with 0xA5 at creation and counts how much of the
         * fill is still intact, the Chapter 7 stack-painting measurement. */
        const UBaseType_t free_words = uxTaskGetStackHighWaterMark(*k_tasks[i].handle);
        console_printf("[Monitor]   %-7s stack: %4lu of %4lu B never used\r\n",
                       k_tasks[i].name,
                       (unsigned long)(free_words * sizeof(StackType_t)),
                       (unsigned long)(k_tasks[i].depth_words * sizeof(StackType_t)));
    }

#if (DAQ_DEMO_STACK_OVERFLOW != 0)
    /* Greedy is reported apart: its stack is the static one above. */
    console_printf("[Monitor]   Greedy  stack: %4lu of %4lu B never used, "
                   "%lu B written below it into the guard\r\n",
                   (unsigned long)(uxTaskGetStackHighWaterMark(s_greedy_task) * sizeof(StackType_t)),
                   (unsigned long)(GREEDY_STACK_WORDS * sizeof(StackType_t)),
                   (unsigned long)greedy_guard_bytes_used());
#endif

    console_printf("[Monitor] drops: sample %lu, record %lu | late ADC blocks %lu, "
                   "timeouts %lu, DMA errors %lu, ADC overrun %d\r\n",
                   (unsigned long)s_sample_drops, (unsigned long)s_record_drops,
                   (unsigned long)s_late_blocks, (unsigned long)s_adc_timeouts,
                   (unsigned long)s_dma_errors, adc1_overrun());
    console_printf("[Monitor] sensor errors: BME280 %lu, ADXL345 %lu | health misses %lu | "
                   "BME280 blocking read %lu us (worst %lu us)\r\n",
                   (unsigned long)s_env_errors, (unsigned long)s_motion_errors,
                   (unsigned long)s_health_misses,
                   (unsigned long)s_bme_us_last, (unsigned long)s_bme_us_worst);
}

/* -------------------------------------------------------------------------
 * monitor_task
 *
 * argument  unused
 * ------------------------------------------------------------------------- */
static void monitor_task(void *argument)
{
    (void)argument;

#if (DAQ_USE_WATCHDOG != 0)
    /* Freeze the IWDG while the core is halted at a breakpoint (Chapter 4),
     * then start it: LSI / 32 = about 1 kHz, 2000 counts = about 2 s, and
     * anywhere from 1.4 s to 3.8 s across the LSI's 17 to 47 kHz range. */
    DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;
    iwdg_start(IWDG_PRE_32, 1999U);
#endif

    TickType_t last_report = xTaskGetTickCount();
    for (;;)
    {
        /* Wait for ALL three alive bits (pdTRUE), clearing them on the way
         * out (pdTRUE), for at most one health period. Normally they all
         * arrive within one 100 ms cycle and the call returns early. */
        const EventBits_t bits = xEventGroupWaitBits(s_health, DAQ_ALIVE_ALL,
                                                     pdTRUE, pdTRUE,
                                                     pdMS_TO_TICKS(DAQ_HEALTH_PERIOD_MS));
        if ((bits & DAQ_ALIVE_ALL) == DAQ_ALIVE_ALL)
        {
            /* Proof of life from all three pipeline tasks, and implicitly
             * from this task too, since it got the CPU to get here. */
#if (DAQ_USE_WATCHDOG != 0)
            iwdg_refresh();
#endif
        }
        else
        {
            /* Timed out with at least one bit missing. The watchdog is not
             * fed; if this repeats for the IWDG timeout, the board resets.
             * The bits that did arrive were not cleared by the wait (it only
             * clears on success), so clear them now and start fresh. */
            s_health_misses++;
            (void)xEventGroupClearBits(s_health, DAQ_ALIVE_ALL);   /* start fresh */
            console_printf("[Monitor] health check failed: missing%s%s%s\r\n",
                           ((bits & DAQ_ALIVE_SENSOR) == 0U) ? " Sensor" : "",
                           ((bits & DAQ_ALIVE_PROC)   == 0U) ? " Proc"   : "",
                           ((bits & DAQ_ALIVE_COMM)   == 0U) ? " Comm"   : "");
        }

        if ((TickType_t)(xTaskGetTickCount() - last_report) >= pdMS_TO_TICKS(DAQ_MONITOR_PERIOD_MS))
        {
            last_report = xTaskGetTickCount();
            monitor_report();
        }
    }
}


/* =========================================================================
 * daq_start
 *
 * Order matters in two places, and does not in a third that looks like it
 * should:
 *   - queues, event group, and timers before the tasks, because a task may
 *     run the instant the scheduler starts and use them at once;
 *   - bme280_set_time_source() before the Sensor task's first read;
 *   - the order of the xTaskCreate() calls themselves does not matter: when
 *     the scheduler starts, it runs the highest-priority Ready task, no
 *     matter which was created first.
 * ========================================================================= */
int daq_start(const daq_hw_status_t *hw)
{
    if (hw == NULL)
    {
        return -1;
    }
    s_hw = *hw;

    /* Every object is created once, here, before the scheduler starts.
     * Nothing is ever deleted, so heap_4's ability to free is never used;
     * heap_1 would serve this program just as well (Section 8.5). */
    s_sample_q    = xQueueCreate(DAQ_SAMPLE_QUEUE_DEPTH, sizeof(daq_sample_t));
    s_record_q    = xQueueCreate(DAQ_RECORD_QUEUE_DEPTH, sizeof(daq_record_t));
    s_health      = xEventGroupCreate();
    s_alarm_timer = xTimerCreate("Alarm", pdMS_TO_TICKS(DAQ_ALARM_HOLD_MS),
                                 pdFALSE, NULL, alarm_off);     /* one-shot     */
    s_beat_timer  = xTimerCreate("Heartbeat", pdMS_TO_TICKS(HEARTBEAT_MS),
                                 pdTRUE, NULL, heartbeat);      /* auto-reload  */
    if ((s_sample_q == NULL) || (s_record_q == NULL) || (s_health == NULL) ||
        (s_alarm_timer == NULL) || (s_beat_timer == NULL))
    {
        return -1;
    }
    /* Names for the debugger: with the queue registry, STM32CubeIDE's
     * FreeRTOS views show "samples" and "records" instead of bare addresses.
     * With "console" (console.c), "B1" (rtos_button.c), and the timer
     * service's own "TmrQ", this program uses 5 of the 8 registry slots the
     * .ioc's QUEUE_REGISTRY_SIZE gives. */
    vQueueAddToRegistry(s_sample_q, "samples");
    vQueueAddToRegistry(s_record_q, "records");

    /* The blocking BME280 read gets a real millisecond deadline from the
     * RTOS tick, as Chapter 6 gave it one from the super-loop's tick. */
    bme280_set_time_source(daq_now_ms);

    if ((xTaskCreate(ui_task,      "UI",      DAQ_STACK_UI,      NULL, DAQ_PRIO_UI,      &s_ui_task)      != pdPASS) ||
        (xTaskCreate(sensor_task,  "Sensor",  DAQ_STACK_SENSOR,  NULL, DAQ_PRIO_SENSOR,  &s_sensor_task)  != pdPASS) ||
        (xTaskCreate(proc_task,    "Proc",    DAQ_STACK_PROC,    NULL, DAQ_PRIO_PROC,    &s_proc_task)    != pdPASS) ||
        (xTaskCreate(comm_task,    "Comm",    DAQ_STACK_COMM,    NULL, DAQ_PRIO_COMM,    &s_comm_task)    != pdPASS) ||
        (xTaskCreate(monitor_task, "Monitor", DAQ_STACK_MONITOR, NULL, DAQ_PRIO_MONITOR, &s_monitor_task) != pdPASS))
    {
        return -1;
    }
#if (DAQ_DEMO_STACK_OVERFLOW != 0)
    /* Paint the guard, then hand FreeRTOS only the part above it. Static
     * creation allocates nothing from the heap and cannot fail for lack of
     * memory; it needs configSUPPORT_STATIC_ALLOCATION, which STM32CubeMX
     * enables by default ("Memory Allocation: Dynamic / Static"). */
    for (uint32_t i = 0U; i < GREEDY_GUARD_WORDS; i++)
    {
        s_greedy_mem[i] = GREEDY_GUARD_PAINT;
    }
    s_greedy_task = xTaskCreateStatic(greedy_task, "Greedy", GREEDY_STACK_WORDS, NULL,
                                      DAQ_PRIO_MONITOR,
                                      &s_greedy_mem[GREEDY_GUARD_WORDS], &s_greedy_tcb);
    if (s_greedy_task == NULL)
    {
        return -1;
    }
#endif

    /* Timer commands sent before the scheduler starts wait in the timer
     * queue and take effect as soon as the timer task first runs. */
    if (xTimerStart(s_beat_timer, 0U) != pdPASS)
    {
        return -1;
    }
    return 0;
}
