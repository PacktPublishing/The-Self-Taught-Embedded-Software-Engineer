/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    main_Ex_8_2_Task_Priorities.c
 * @author  Renato Soriano
 * @brief   Chapter 8 - Exercise 8.2: three tasks at three priorities, and
 *          preemption you can watch on the terminal   [VCP build]
 *
 * @target  STM32F446RE - Nucleo-F446RE (ARM Cortex-M4)
 * @board   No wiring. LD2 is not used.
 * @output  Serial terminal on the ST-Link VCP at 115200 8N1
 *
 * @details Three tasks, each written to be easy to recognize on the screen:
 *
 *              task  priority  behavior                        prints
 *              High  3         wakes every 100 ms, computes    <H>
 *                              for 1 ms, sleeps again
 *              Med   2         wakes every 2000 ms, reports,   one [Med] line
 *                              suspends or resumes Low
 *              Low   1         never sleeps: computes in 5 ms  a dot per chunk,
 *                              chunks, forever                 a summary per 40
 *
 *          What to look for:
 *
 *          1. Preemption. Low prints dots one after another. Every 100 ms a
 *             <H> appears in the middle of a row of dots: High became ready,
 *             it outranks Low, so the scheduler stopped Low mid-loop, ran
 *             High, and put Low back exactly where it was. Low never notices.
 *          2. Determinism at the top. Med prints how late High woke, worst
 *             case. High uses vTaskDelayUntil(), which schedules each wake
 *             from the previous wake time rather than from "now", and High
 *             outranks everything, so it reads 0 ms however busy Low is.
 *          3. Task states. Med prints what eTaskGetState() reports for the
 *             other two. High is Blocked (waiting for its next period). Low
 *             is Ready while it runs, because Med itself is Running at that
 *             moment, and Suspended every other report.
 *          4. Starvation. Low never blocks, so while it runs nothing at
 *             priority 0 gets the CPU: neither the idle task nor the idle
 *             meter, whose count in Med's line stays at 0. Suspend Low and
 *             the count jumps. A task that never blocks starves every task 
 *             below it; that is why every task in a real design waits for 
 *             something.
 *
 *          Notice that the output gets broken up: a <H> inside a row of dots,
 *          sometimes a Med line starting in the middle of one. That is
 *          preemption made visible, and it is also a bug. Three tasks share
 *          one UART with nothing to stop them interrupting each other's
 *          output. Exercise 8.3a fixes it with a mutex.
 *
 *          Low "computes" with busy_work_ms(), which counts loop iterations
 *          calibrated at startup. A preempted task resumes its count where it
 *          stopped, so this behaves like real computation.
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
#include "uart_driver_dma.h"
#include "idle_meter.h"
#include "busy_work.h"
#include "itm_debug.h"
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* FreeRTOS priorities: a higher number is MORE urgent, the opposite of NVIC
 * interrupt priorities. 0 belongs to the idle task, so application tasks
 * start at 1. */
#define PRIO_LOW            (tskIDLE_PRIORITY + 1U)
#define PRIO_MED            (tskIDLE_PRIORITY + 2U)
#define PRIO_HIGH           (tskIDLE_PRIORITY + 3U)

#define HIGH_PERIOD_MS      (100U)      /* High wakes 10 times a second     */
#define HIGH_WORK_MS        (1U)        /* and computes for 1 ms each time  */
#define MED_PERIOD_MS       (2000U)     /* Med reports every 2 s            */
#define LOW_CHUNK_MS        (5U)        /* Low prints one dot per 5 ms      */
#define LOW_DOTS_PER_LINE   (40U)       /* 40 dots = 200 ms of Low's work   */

/* Stack depths in words (4 bytes each). Every task here calls snprintf()
 * with a local buffer, which sets the size; Med has the longest line. */
#define HIGH_STACK_WORDS    (256U)
#define MED_STACK_WORDS     (384U)
#define LOW_STACK_WORDS     (256U)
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
/* Task handles: Med needs them to read the other tasks' states and to
 * suspend and resume Low. Written once by xTaskCreate() in app_init(). */
static TaskHandle_t s_high = NULL;
static TaskHandle_t s_low  = NULL;

/* Written by one task, read by Med. Single 32-bit stores: atomic here. */
static volatile uint32_t s_high_wakes      = 0U;   /* High: periods run   */
static volatile uint32_t s_high_late_max   = 0U;   /* High: ms, worst case */
static volatile uint32_t s_low_chunks      = 0U;   /* Low: 5 ms chunks done */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
void StartDefaultTask(void *argument);

/* USER CODE BEGIN PFP */
static void high_task(void *argument);
static void med_task(void *argument);
static void low_task(void *argument);
static void app_init(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* -------------------------------------------------------------------------
 * state_name
 *
 * eTaskGetState() returns an enum; print it as a word.
 * ------------------------------------------------------------------------- */
static const char *state_name(eTaskState state)
{
    switch (state)
    {
        case eRunning:   return "Running";
        case eReady:     return "Ready";
        case eBlocked:   return "Blocked";
        case eSuspended: return "Suspended";
        case eDeleted:   return "Deleted";
        default:         return "Invalid";
    }
}

/* =========================================================================
 * high_task  (priority 3)
 *
 * First job: calibrate busy_work while it is the only task that can run
 * (it outranks the other two, and it does not block until calibration is
 * done). Then a strict 100 ms period with vTaskDelayUntil().
 *
 * vTaskDelayUntil(&wake, period) sleeps until wake + period and then
 * advances wake by one period. Because the next deadline is computed from
 * the last deadline, not from the moment the call is made, time spent
 * working or printing never accumulates into drift. Compare Exercise 8.1,
 * where vTaskDelay() made every status line land a few milliseconds later
 * than the one before.
 * ========================================================================= */
static void high_task(void *argument)
{
    (void)argument;

    /* About 100 ms of pure computation. Med and Low are Ready but cannot
     * run, because High outranks them and never blocks during it, so the
     * measurement sees only High's own CPU time. */
    busy_work_calibrate();

    char msg[96];
    (void)snprintf(msg, sizeof(msg),
                   "busy_work calibrated: %lu loops per ms of CPU time\r\n",
                   (unsigned long)busy_work_loops_per_ms());
    (void)uart2_write_string(msg);

    /* The reference point for every later deadline. vTaskDelayUntil()
     * updates it in place, so it must outlive the loop: a local declared
     * here, on this task's stack, does exactly that. */
    TickType_t wake = xTaskGetTickCount();
    for (;;)
    {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(HIGH_PERIOD_MS));

        /* How late did this wake happen compared with its deadline? After
         * the call, wake holds the deadline that just passed, so "now minus
         * wake" is the lateness in ticks (1 tick = 1 ms). */
        const uint32_t late = (uint32_t)(xTaskGetTickCount() - wake);
        if (late > s_high_late_max)
        {
            s_high_late_max = late;
        }
        s_high_wakes++;

        busy_work_ms(HIGH_WORK_MS);

        /* Unprotected on purpose: this "<H>" can land in the middle of
         * someone else's output. That is the visible proof of preemption,
         * and the problem Exercise 8.3a solves. */
        (void)uart2_write_string("<H>");
    }
}

/* =========================================================================
 * med_task  (priority 2)
 *
 * Every 2 s: report, then flip Low between Suspended and Ready. While Med
 * runs it is the Running task, so Low can only be Ready (preempted) or
 * Suspended at that moment, and High can only be Blocked.
 * ========================================================================= */
static void med_task(void *argument)
{
    (void)argument;
    TickType_t wake = xTaskGetTickCount();
    uint32_t   idle_before   = idle_meter_count();
    uint32_t   chunks_before = s_low_chunks;
    uint8_t    low_suspended = 0U;
    char       line[176];

    for (;;)
    {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(MED_PERIOD_MS));

        const uint32_t idle_now   = idle_meter_count();
        const uint32_t chunks_now = s_low_chunks;

        (void)snprintf(line, sizeof(line),
            "\r\n[Med] t=%lu ms | High: %s, %lu wakes, worst late %lu ms | "
            "Low: %s, %lu ms of work | idle meter %lu\r\n",
            (unsigned long)xTaskGetTickCount(),
            state_name(eTaskGetState(s_high)),
            (unsigned long)s_high_wakes, (unsigned long)s_high_late_max,
            state_name(eTaskGetState(s_low)),
            (unsigned long)((chunks_now - chunks_before) * LOW_CHUNK_MS),
            (unsigned long)(idle_now - idle_before));
        (void)uart2_write_string(line);

        /* Suspended is the only state a task cannot leave by itself: no
         * timeout or event will make Low Ready again until another task
         * calls vTaskResume(). */
        if (low_suspended == 0U)
        {
            (void)uart2_write_string("[Med] suspending Low: watch the idle meter rise\r\n");
            vTaskSuspend(s_low);           /* Low leaves the scheduler's lists */
            low_suspended = 1U;
        }
        else
        {
            (void)uart2_write_string("[Med] resuming Low\r\n");
            vTaskResume(s_low);            /* back to Ready; runs when Med blocks */
            low_suspended = 0U;
        }

        /* Start the next 2 s measurement window from here. */
        idle_before   = idle_meter_count();
        chunks_before = s_low_chunks;
    }
}

/* =========================================================================
 * low_task  (priority 1)
 *
 * Deliberately badly behaved: it never blocks. It gets the CPU only when
 * High and Med are both waiting, which is most of the time, and it keeps it
 * until one of them becomes ready. It also keeps the idle task (priority 0)
 * from ever running.
 * ========================================================================= */
static void low_task(void *argument)
{
    (void)argument;
    uint32_t dots = 0U;
    char     line[64];

    for (;;)
    {
        /* 5 ms of counted work. If High or Med becomes Ready in the middle,
         * the scheduler takes the CPU away right there, and Low continues
         * the same count when it gets the CPU back. */
        busy_work_ms(LOW_CHUNK_MS);
        s_low_chunks++;
        (void)uart2_write_string(".");
        dots++;

        if (dots == LOW_DOTS_PER_LINE)
        {
            dots = 0U;
            (void)snprintf(line, sizeof(line), " Low: %lu chunks\r\n",
                           (unsigned long)s_low_chunks);
            (void)uart2_write_string(line);
        }
    }
}

/* =========================================================================
 * app_init
 *
 * Peripherals first, tasks last (see Exercise 8.1 for why the order
 * matters). Creating High with the highest priority guarantees it runs
 * first once the scheduler starts, which is what lets it calibrate.
 * ========================================================================= */
static void app_init(void)
{
    if ((HAL_RCC_GetPCLK1Freq() != APB1_CLOCK_HZ) ||
        (HAL_RCC_GetPCLK2Freq() != APB2_CLOCK_HZ))
    {
        Error_Handler();
    }

    const uart_config_t uart = { .baud = 115200U };
    if (uart2_init(&uart) != UART_OK)
    {
        Error_Handler();
    }
    (void)uart2_write_string("\r\nChapter 8 - Exercise 8.2: task priorities and preemption (VCP)\r\n");

    /* One compound check: if any creation fails, stop. The || evaluates
     * left to right and stops at the first failure, so no task is created
     * after one has failed. */
    if ((xTaskCreate(high_task, "High", HIGH_STACK_WORDS, NULL, PRIO_HIGH, &s_high) != pdPASS) ||
        (xTaskCreate(med_task,  "Med",  MED_STACK_WORDS,  NULL, PRIO_MED,  NULL)    != pdPASS) ||
        (xTaskCreate(low_task,  "Low",  LOW_STACK_WORDS,  NULL, PRIO_LOW,  &s_low)  != pdPASS))
    {
        Error_Handler();
    }

    /* The spare-CPU gauge Med reports: a task at the idle task's priority. */
    if (idle_meter_start() != 0)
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
