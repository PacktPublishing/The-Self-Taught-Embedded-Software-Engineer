/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    main_Ex_8_4_Queue_ADC_Producer_Consumer.c
 * @author  Renato Soriano
 * @brief   Chapter 8 - Exercise 8.4: a producer task reads the ADC and sends
 *          values through a queue to a consumer task that logs them over
 *          UART. The DMA interrupt wakes the producer with a task
 *          notification   [VCP build]
 *
 * @target  STM32F446RE - Nucleo-F446RE (ARM Cortex-M4)
 * @board   Potentiometer wiper on PA0 (A0), as in Chapter 7. B1 on PC13.
 * @output  Serial terminal on the ST-Link VCP at 115200 8N1
 *
 * @details The sampling front end is Chapter 7's Exercise 7.4b, reused
 *          unchanged: TIM2 triggers a three-channel ADC1 scan 1000 times a
 *          second (potentiometer, VREFINT, temperature sensor), and DMA2
 *          Stream 0 fills a circular buffer of two 100-scan blocks. What
 *          changes is who reacts when a block is ready.
 *
 *          In Chapter 7 the DMA callback raised a volatile flag and the main
 *          loop spun on it. Here the callback calls vTaskNotifyGiveFromISR()
 *          on the producer task. A task notification is a counter built into
 *          every task, so this wakes the producer without creating any
 *          kernel object, which makes it the lightest ISR-to-task signal
 *          FreeRTOS offers. The producer sleeps in ulTaskNotifyTake(), which
 *          returns the count and clears it: more than one means blocks
 *          finished faster than the producer handled them, and it reports
 *          that as "late".
 *
 *          The producer averages the block into a sample_msg_t and sends a
 *          copy of it to a queue with xQueueSend(). The consumer blocks in
 *          xQueueReceive() until a message arrives and prints it. The queue
 *          decouples their rates: the producer runs every 100 ms whatever the
 *          consumer is doing, and up to QUEUE_DEPTH messages wait in between.
 *
 *              DMA ISR --notify--> Producer (3) --queue(8)--> Consumer (2) --> UART
 *
 *          Press B1 to make the consumer slow: it then sleeps 350 ms after
 *          every line, consuming fewer than three messages a second against
 *          ten produced. Watch "in queue" climb to 8/8 and stay there, and
 *          the drop count start rising: the producer sends with a
 *          zero timeout, so when the queue is full it drops the newest
 *          sample and counts it instead of blocking. Never blocking is the
 *          right policy for a producer paced by hardware, because a producer
 *          that waits on a full queue falls behind its own DMA. Press B1
 *          again and the queue drains.
 *
 *          The interrupt priority rule from Exercise 8.3a applies here too:
 *          DMA2 Stream 0 calls a FromISR function, so its NVIC priority is
 *          set to 6 before the stream is enabled.
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "gpio_driver.h"
#include "adc_driver.h"
#include "uart_driver_dma.h"
#include "console.h"
#include "rtos_button.h"
#include "cycle_counter.h"
#include "itm_debug.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* One queue item. xQueueSend() copies the whole struct into the queue's own
 * storage, so the producer may reuse its local copy at once and nothing is
 * shared between the tasks except the queue. */
typedef struct
{
    uint32_t   seq;          /* block number since start                 */
    TickType_t tick;         /* when the producer handled it             */
    uint32_t   pot_mv;       /* potentiometer, scaled by measured VDDA   */
    uint32_t   vdda_mv;      /* from VREFINT and its factory calibration */
    int32_t    die_c100;     /* die temperature, hundredths of a degree  */
} sample_msg_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* The producer outranks the consumer: it is paced by hardware and must
 * never miss a block, while the consumer can fall behind as long as the
 * queue absorbs the difference. The button task outranks both. */
#define PRIO_CONSUMER       (tskIDLE_PRIORITY + 2U)
#define PRIO_PRODUCER       (tskIDLE_PRIORITY + 3U)
#define PRIO_BUTTON         (tskIDLE_PRIORITY + 4U)
#define PRODUCER_STACK      (256U)      /* words: averaging, no formatting */
#define CONSUMER_STACK      (384U)      /* words: the longest printf call  */
#define BUTTON_STACK        (256U)

/* 8 messages = 800 ms of samples the consumer may lag before drops start.
 * 350 ms per line makes the consumer take fewer than three messages per
 * second against ten produced, so the queue fills in about a second. */
#define QUEUE_DEPTH         (8U)
#define SLOW_CONSUMER_MS    (350U)

/* ADC geometry, as in Exercise 7.4b: three channels per scan, 1000 scans a
 * second, a circular buffer of two 100-scan blocks. The DMA fills one half
 * while the producer reads the other. */
#define POT_PORT            GPIOA
#define POT_PIN             (0U)
#define SAMPLE_RATE_HZ      (1000UL)
#define CHANNELS            (3U)
#define SCANS_PER_BLOCK     (100U)
#define BLOCK_SAMPLES       (SCANS_PER_BLOCK * CHANNELS)
#define BUFFER_SAMPLES      (2U * BLOCK_SAMPLES)

/* DMA2 Stream 0 calls vTaskNotifyGiveFromISR(), so it must sit at or below
 * the FreeRTOS syscall line in urgency: numerically 5 or more. */
#define ADC_DMA_IRQ_PRIORITY  (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY + 1U)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE BEGIN PV */
static uint16_t      s_samples[BUFFER_SAMPLES];   /* written by DMA, forever */
static QueueHandle_t s_queue    = NULL;           /* producer -> consumer    */
static TaskHandle_t  s_producer = NULL;           /* target of the ISR's notify */

/* ISR to producer: which half finished last. */
static volatile uint8_t  s_block_index = 0U;
static volatile uint32_t s_dma_errors  = 0U;

/* Producer to consumer, for the status line. One writer each (the
 * producer), one reader (the consumer): plain 32-bit counters suffice. */
static volatile uint32_t s_drops        = 0U;     /* queue full, sample lost */
static volatile uint32_t s_late_blocks  = 0U;     /* blocks the producer missed */
static volatile uint32_t s_adc_timeouts = 0U;     /* 500 ms with no block */

static volatile uint8_t s_slow_consumer = 0U;     /* set by the button task */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
void StartDefaultTask(void *argument);

/* USER CODE BEGIN PFP */
static void producer_task(void *argument);
static void consumer_task(void *argument);
static void button_task(void *argument);
static void app_init(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* -------------------------------------------------------------------------
 * on_adc_dma  (interrupt context, from DMA2_Stream0_IRQHandler in dma_driver.c)
 *
 * Record which half is ready and notify the producer. Nothing else: the
 * averaging happens in the task, where it can be preempted.
 * ------------------------------------------------------------------------- */
static void on_adc_dma(uint32_t events)
{
    if ((events & (DMA_EVT_HALF | DMA_EVT_COMPLETE)) != 0U)
    {
        BaseType_t woken = pdFALSE;

        /* Half transfer: the first block is ready. Complete: the second. */
        s_block_index = ((events & DMA_EVT_COMPLETE) != 0U) ? 1U : 0U;

        /* Add one to the producer's notification value; wakes it if it is
         * waiting in ulTaskNotifyTake(). No queue or semaphore object
         * involved: the counter is part of every task's control block. */
        vTaskNotifyGiveFromISR(s_producer, &woken);

        /* The producer outranks whatever was running (unless the button
         * task was), so this normally switches to it on interrupt exit. */
        portYIELD_FROM_ISR(woken);
    }
    if ((events & (DMA_EVT_XFER_ERR | DMA_EVT_DIRECT_ERR)) != 0U)
    {
        s_dma_errors++;
    }
}

/* =========================================================================
 * producer_task  (priority 3)
 *
 * Starts the Chapter 7 sampling chain from inside the task, so the first
 * notification can only arrive once the scheduler is running, then turns
 * every finished block into one queue message.
 * ========================================================================= */
static void producer_task(void *argument)
{
    (void)argument;

    (void)adc1_init();
    adc1_enable_internal_channels();
    const adc_channel_cfg_t seq[CHANNELS] = {
        { ADC_CH_POT,     ADC_SMP_84  },
        { ADC_CH_VREFINT, ADC_SMP_480 },
        { ADC_CH_TEMP,    ADC_SMP_480 }
    };
    (void)adc1_set_sequence(seq, CHANNELS);

    NVIC_SetPriority(DMA2_Stream0_IRQn, ADC_DMA_IRQ_PRIORITY);  /* before enabling */
    if (adc1_start_timer_dma(s_samples, (uint16_t)BUFFER_SAMPLES, SAMPLE_RATE_HZ,
                             1U, on_adc_dma) != ADC_OK)
    {
        Error_Handler();
    }

    uint32_t seq_no = 0U;
    for (;;)
    {
        /* Sleep until the DMA says a block is ready. pdTRUE clears the count
         * on the way out and returns what it was, so one call consumes every
         * pending signal at once (binary-semaphore style) while still saying
         * how many there were. pdFALSE would take them one at a time, like a
         * counting semaphore. */
        const uint32_t pending = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500U));
        if (pending == 0U)
        {
            s_adc_timeouts++;                /* 500 ms with no block: TIM2/ADC/DMA stopped */
            continue;
        }
        if (pending > 1U)
        {
            s_late_blocks += pending - 1U;   /* older blocks were overwritten */
        }

        /* The DMA writes s_samples[] behind the compiler's back; the barrier
         * keeps every read below it (Chapter 7, Exercise 7.4b). */
        __COMPILER_BARRIER();
        const uint32_t base = (uint32_t)s_block_index * BLOCK_SAMPLES;
        uint32_t sum_pot = 0U;
        uint32_t sum_ref = 0U;
        uint32_t sum_ts  = 0U;
        for (uint32_t s = 0U; s < SCANS_PER_BLOCK; s++)
        {
            const uint32_t i = base + (s * CHANNELS);
            sum_pot += s_samples[i];
            sum_ref += s_samples[i + 1U];
            sum_ts  += s_samples[i + 2U];
        }

        /* Build the message in a local; the queue keeps its own copy. */
        sample_msg_t msg;
        seq_no++;
        msg.seq      = seq_no;
        msg.tick     = xTaskGetTickCount();
        msg.vdda_mv  = adc1_vdda_mv((uint16_t)(sum_ref / SCANS_PER_BLOCK));
        msg.pot_mv   = adc1_raw_to_mv((uint16_t)(sum_pot / SCANS_PER_BLOCK), msg.vdda_mv);
        msg.die_c100 = adc1_temp_centi_c((uint16_t)(sum_ts / SCANS_PER_BLOCK), msg.vdda_mv);

        /* Timeout 0: never wait for room. A full queue costs one sample. */
        if (xQueueSend(s_queue, &msg, 0U) != pdPASS)
        {
            s_drops++;
        }
    }
}

/* =========================================================================
 * consumer_task  (priority 2)
 *
 * Blocks on the queue, prints what it receives. uxQueueMessagesWaiting()
 * after the receive shows how far behind the consumer is.
 * ========================================================================= */
static void consumer_task(void *argument)
{
    (void)argument;
    sample_msg_t msg;

    for (;;)
    {
        /* Blocked until a message arrives; the oldest one comes out first
         * (a FreeRTOS queue is FIFO), copied into msg. */
        if (xQueueReceive(s_queue, &msg, portMAX_DELAY) != pdPASS)
        {
            continue;
        }
        /* Messages in the queue at the moment this one was taken out,
         * counting this one: 1 means the consumer is keeping up, QUEUE_DEPTH
         * means the queue was full. */
        const UBaseType_t depth = uxQueueMessagesWaiting(s_queue) + 1U;
        const uint32_t mag = (uint32_t)((msg.die_c100 < 0) ? -msg.die_c100 : msg.die_c100);

        console_printf("#%5lu t=%6lu ms  pot %4lu mV  VDDA %4lu mV  die %s%lu.%02lu C"
                       " | in queue %lu/%u  drops %lu  late %lu  dmaerr %lu  ovr %d\r\n",
                       (unsigned long)msg.seq, (unsigned long)msg.tick,
                       (unsigned long)msg.pot_mv, (unsigned long)msg.vdda_mv,
                       (msg.die_c100 < 0) ? "-" : "",
                       (unsigned long)(mag / 100U), (unsigned long)(mag % 100U),
                       (unsigned long)depth, (unsigned)QUEUE_DEPTH,
                       (unsigned long)s_drops, (unsigned long)s_late_blocks,
                       (unsigned long)s_dma_errors, adc1_overrun());

        /* The deliberate bottleneck. While the consumer sleeps here, the
         * producer keeps adding a message every 100 ms. */
        if (s_slow_consumer != 0U)
        {
            vTaskDelay(pdMS_TO_TICKS(SLOW_CONSUMER_MS));
        }
    }
}

/* =========================================================================
 * button_task  (priority 4): B1 toggles the slow consumer
 * ========================================================================= */
static void button_task(void *argument)
{
    (void)argument;
    for (;;)
    {
        if (rtos_button_wait_press(portMAX_DELAY) == 0)
        {
            continue;
        }
        s_slow_consumer = (s_slow_consumer != 0U) ? (uint8_t)0U : (uint8_t)1U;
        console_printf("[B1] consumer is now %s\r\n",
                       (s_slow_consumer != 0U) ? "SLOW (350 ms per line): watch the queue fill"
                                               : "fast: the queue drains");
    }
}

/* =========================================================================
 * app_init
 * ========================================================================= */
static void app_init(void)
{
    if ((HAL_RCC_GetPCLK1Freq() != APB1_CLOCK_HZ) ||
        (HAL_RCC_GetPCLK2Freq() != APB2_CLOCK_HZ))
    {
        Error_Handler();
    }

    cycle_counter_init();

    /* PA0 in analog mode: digital input buffer off, so the pin reads the
     * potentiometer voltage cleanly (Chapter 7). */
    const gpio_config_t pot = {
        .pin = POT_PIN, .mode = GP_MODE_ANALOG, .otype = GP_OTYPE_PUSHPULL,
        .pull = GP_PULL_NONE, .af = GP_AF_NONE, .speed = GP_SPEED_LOW
    };
    gpio_init(POT_PORT, &pot);

    const uart_config_t uart = { .baud = 115200U };
    if (uart2_init(&uart) != UART_OK)
    {
        Error_Handler();
    }
    if ((console_init() != 0) || (rtos_button_init() != 0))
    {
        Error_Handler();
    }

    /* xQueueCreate(depth, item size): storage for QUEUE_DEPTH copies of a
     * sample_msg_t comes from the FreeRTOS heap, once, here. */
    s_queue = xQueueCreate(QUEUE_DEPTH, sizeof(sample_msg_t));
    if (s_queue == NULL)
    {
        Error_Handler();
    }
    vQueueAddToRegistry(s_queue, "samples");   /* named in the debugger's RTOS views */

    console_write("\r\nChapter 8 - Exercise 8.4: ADC producer, queue, UART consumer (VCP)\r\n"
                  "Turn the potentiometer. Press B1 to slow the consumer down.\r\n");

    if ((xTaskCreate(producer_task, "Producer", PRODUCER_STACK, NULL, PRIO_PRODUCER, &s_producer) != pdPASS) ||
        (xTaskCreate(consumer_task, "Consumer", CONSUMER_STACK, NULL, PRIO_CONSUMER, NULL)        != pdPASS) ||
        (xTaskCreate(button_task,   "Button",   BUTTON_STACK,   NULL, PRIO_BUTTON,   NULL)        != pdPASS))
    {
        Error_Handler();
    }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  /* USER CODE BEGIN 2 */
  /* Nothing here. Drivers, kernel objects, and tasks are created in
   * app_init(), called from USER CODE BEGIN RTOS_THREADS below, after
   * osKernelInitialize(). */
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* Everything the exercise needs is created here, between the two
   * generated kernel calls. (The generated line just above creates the
   * .ioc's defaultTask, which deletes itself the first time it runs; see
   * USER CODE BEGIN 5 at the end of this file.)
   *   osKernelInitialize()  (above) moves the CMSIS-RTOS2 wrapper to its
   *                         ready state. CMSIS-RTOS2 requires it before any
   *                         other RTOS call, so this is the first legal
   *                         place to create kernel objects.
   *   app_init()            drivers, kernel objects, and tasks, created with
   *                         the native FreeRTOS API.
   *   osKernelStart()       (below) calls vTaskStartScheduler(), which
   *                         creates the idle and timer tasks, starts the
   *                         SysTick tick, and switches to the highest-
   *                         priority Ready task. It never returns. */
  app_init();
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */
  /* Generated by STM32CubeMX from the board's pin labels: LD2 (PA5), B1
   * (PC13, EXTI on the falling edge, but with its NVIC line left off), and
   * the USART2 pins. The book's drivers set the same pins up again in
   * app_init() with the same modes, so the two never disagree. The NVIC
   * line stays off unless an exercise enables it through
   * rtos_button_init(), which sets its priority first. */
  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : USART_TX_Pin USART_RX_Pin */
  GPIO_InitStruct.Pin = USART_TX_Pin|USART_RX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN 5 */
  /* STM32CubeMX adds a defaultTask to every new FREERTOS configuration
   * (the Tasks and Queues tab does not let it be deleted), and the
   * generated main() above creates it with osThreadNew() at
   * osPriorityNormal (24). This book creates its own tasks in app_init(),
   * so the default task has nothing to do. Instead of the generated
   * osDelay(1) loop, which would wake it every millisecond above every
   * exercise task, it deletes itself the first time it runs. The idle task
   * then returns its stack and control block to the FreeRTOS heap, which
   * is why the capstone's "lowest ever" heap figure stays below the
   * current one by that 512-byte stack, the control block, and 8 bytes of
   * heap bookkeeping for each of the two. */
  (void)argument;
  vTaskDelete(NULL);
  /* USER CODE END 5 */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM7 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */
  /* TIM7 is the HAL time base (SYS > Timebase Source in the .ioc), because
   * FreeRTOS owns SysTick for its own tick. This callback keeps HAL_GetTick()
   * and HAL_Delay() working. TIM7 runs at priority 15, so it is masked
   * from the first FreeRTOS object created (task, queue, semaphore, or
   * mutex) until osKernelStart(): HAL_Delay() would hang in that window. */
  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM7)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  itm_send_string("ERROR: trapped in Error_Handler.\r\n");
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  (void)file;
  (void)line;
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
