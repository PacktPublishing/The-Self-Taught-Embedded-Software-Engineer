/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    main_Ex_8_3b_Priority_Inversion.c
 * @author  Renato Soriano
 * @brief   Chapter 8 - Exercise 8.3b: create a priority inversion on purpose,
 *          then fix it with a priority-inheritance mutex   [VCP build]
 *
 * @target  STM32F446RE - Nucleo-F446RE (ARM Cortex-M4)
 * @board   B1 on PC13 (on-board). No wiring.
 * @output  Serial terminal on the ST-Link VCP at 115200 8N1
 *
 * @details Three tasks share a 1 s cycle, offset so the same collision
 *          happens in every cycle:
 *
 *              t (ms)  task (priority)   what it does
 *              0       Low  (1)          takes the lock, computes 50 ms, gives
 *              10      High (3)          wants the lock, computes 5 ms with it
 *              20      Med  (2)          computes 200 ms; never touches the lock
 *
 *          With a binary semaphore as the lock:
 *              At 10 ms High blocks, because Low holds the lock. At 20 ms Med
 *              becomes ready. Med outranks Low, so the scheduler runs Med, and
 *              Low, the one task that could release High, waits behind it.
 *              Low finishes only after Med's 200 ms, at about 250 ms. High,
 *              the most urgent task in the system, waited about 240 ms for a
 *              lock that is held for 50. That is priority inversion: a task
 *              of middle priority, unrelated to the lock, delayed the highest
 *              one. The wait grows with Med's work, so it has no bound.
 *
 *          With a mutex as the lock:
 *              At 10 ms High blocks on the mutex, and FreeRTOS raises Low to
 *              High's priority for as long as Low holds it (priority
 *              inheritance). At 20 ms Med is ready but no longer outranks
 *              Low, so Low finishes its remaining 40 ms, gives the mutex at
 *              about 50 ms, drops back to priority 1, and High runs at once.
 *              High waits about 40 ms: the rest of Low's hold time, and
 *              nothing more. Then Med runs.
 *
 *          High prints one line per cycle: which lock was used, how long
 *          High waited, the priority Low was running at just before it gave
 *          the lock (uxTaskPriorityGet() reports the inherited value), and
 *          whether Med finished its 200 ms while High was still waiting.
 *          B1 switches the lock type for the next cycle. The button reaches
 *          its task through the binary semaphore of Exercise 8.3a, which is
 *          the job a binary semaphore is for: signaling. Guarding a shared
 *          resource is the job of a mutex, and this exercise is why.
 *
 *          "Computes" means busy_work_ms(), calibrated at startup, which
 *          counts its own CPU time: a task preempted halfway resumes where it
 *          stopped. A cycle start is aligned for all three tasks from one
 *          shared epoch, so the 10 ms and 20 ms offsets hold exactly.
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
#include "semphr.h"
#include "uart_driver_dma.h"
#include "console.h"
#include "rtos_button.h"
#include "busy_work.h"
#include "cycle_counter.h"
#include "itm_debug.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* Which kind of lock guards the shared resource in a given cycle. The
 * values double as array indexes (High keeps one worst case per kind), so
 * they must stay 0 and 1. */
typedef enum
{
    LOCK_BINARY_SEMAPHORE = 0,
    LOCK_MUTEX            = 1
} lock_kind_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* The three priorities of the classic inversion scenario, plus the button
 * task above them all so it can calibrate first and answer B1 at once. */
#define PRIO_LOW            (tskIDLE_PRIORITY + 1U)
#define PRIO_MED            (tskIDLE_PRIORITY + 2U)
#define PRIO_HIGH           (tskIDLE_PRIORITY + 3U)
#define PRIO_BUTTON         (tskIDLE_PRIORITY + 4U)

/* The timeline of one cycle (see the header). The offsets put each task's
 * arrival at a fixed point in the cycle, so the collision is identical in
 * every cycle and the printed waits can be compared directly. */
#define CYCLE_MS            (1000U)
#define LOW_OFFSET_MS       (0U)
#define HIGH_OFFSET_MS      (10U)
#define MED_OFFSET_MS       (20U)
#define LOW_HOLD_MS         (50U)      /* Low's work while holding the lock */
#define HIGH_HOLD_MS        (5U)       /* High's work while holding it      */
#define MED_WORK_MS         (200U)     /* Med's work, lock-free             */
#define EPOCH_DELAY_MS      (500U)     /* first cycle starts this long after setup */

#define TASK_STACK_WORDS    (256U)     /* words, every task; ample for these */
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
/* The two candidate locks. Both are created once; Low picks one per cycle. */
static SemaphoreHandle_t s_bsem  = NULL;
static SemaphoreHandle_t s_mutex = NULL;

/* The lock in use this cycle, chosen by Low at the start of the cycle while
 * nobody holds either one, and read by High 10 ms later. */
static SemaphoreHandle_t   s_lock       = NULL;
static volatile lock_kind_t s_cycle_kind = LOCK_BINARY_SEMAPHORE;
static volatile lock_kind_t s_next_kind  = LOCK_BINARY_SEMAPHORE;  /* set by B1 */

/* Start of the first cycle, in ticks; written once before any cycle task runs. */
static volatile TickType_t s_epoch = 0U;

/* Evidence for High's report.
 *   s_low_prio_holding  Low's priority sampled just before it gives the
 *                       lock: 1 normally, 3 while it inherits High's
 *   s_med_done_at       tick at which Med finished its 200 ms
 *   s_med_done_cycle    which cycle that was, so a stale finish from an
 *                       earlier cycle is never mistaken for this one */
static volatile UBaseType_t s_low_prio_holding = 0U;
static volatile TickType_t  s_med_done_at      = 0U;
static volatile uint32_t    s_med_done_cycle   = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
void StartDefaultTask(void *argument);

/* USER CODE BEGIN PFP */
static void low_task(void *argument);
static void med_task(void *argument);
static void high_task(void *argument);
static void button_task(void *argument);
static void app_init(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* -------------------------------------------------------------------------
 * kind_name
 *
 * Fixed-width label for a lock kind, so the report columns line up.
 * ------------------------------------------------------------------------- */
static const char *kind_name(lock_kind_t kind)
{
    return (kind == LOCK_MUTEX) ? "mutex           " : "binary semaphore";
}

/* -------------------------------------------------------------------------
 * wait_for_first_cycle
 *
 * Sleep until epoch + offset and return that tick as the reference for
 * vTaskDelayUntil(). Using one epoch for all three tasks is what makes the
 * 10 ms and 20 ms offsets exact in every cycle.
 * ------------------------------------------------------------------------- */
static TickType_t wait_for_first_cycle(uint32_t offset_ms)
{
    const TickType_t first = s_epoch + pdMS_TO_TICKS(offset_ms);
    const TickType_t now   = xTaskGetTickCount();

    /* Normally first is a few hundred ms ahead. If it has somehow already
     * passed, first - now wraps to a huge unsigned number, the test fails,
     * and the task starts at once instead of sleeping for 49 days. */
    if ((TickType_t)(first - now) < (TickType_t)pdMS_TO_TICKS(CYCLE_MS))
    {
        vTaskDelay(first - now);
    }
    return first;
}

/* =========================================================================
 * low_task  (priority 1): the lock holder
 *
 * Takes the lock at the start of every cycle and keeps it for 50 ms of CPU
 * work. "50 ms of work" is not "50 ms of time": when Med takes the CPU
 * away, Low's work simply pauses, and the lock stays held the whole time.
 * That is the whole mechanism of priority inversion.
 * ========================================================================= */
static void low_task(void *argument)
{
    (void)argument;
    TickType_t wake = wait_for_first_cycle(LOW_OFFSET_MS);

    for (;;)
    {
        /* Pick this cycle's lock now, while nobody holds either one. */
        s_cycle_kind = s_next_kind;
        s_lock = (s_cycle_kind == LOCK_MUTEX) ? s_mutex : s_bsem;

        (void)xSemaphoreTake(s_lock, portMAX_DELAY);    /* free at this moment */
        busy_work_ms(LOW_HOLD_MS);

        /* Sampled at the last moment Low still holds the lock. High has
         * been waiting since +10 ms: about 40 ms by now with the mutex,
         * about 240 ms with the binary semaphore, because Med ran first.
         * With the mutex, FreeRTOS raised Low to High's priority when High
         * blocked on it, and NULL here means "the calling task", so this
         * reads the inherited value. */
        s_low_prio_holding = uxTaskPriorityGet(NULL);   /* 1, or 3 if inherited */

        /* Giving the lock back makes High Ready, and High preempts Low
         * inside this call. With the mutex, the give also drops Low back to
         * its own priority first. */
        (void)xSemaphoreGive(s_lock);

        vTaskDelayUntil(&wake, pdMS_TO_TICKS(CYCLE_MS));
    }
}

/* =========================================================================
 * med_task  (priority 2): the bystander that never touches the lock
 *
 * Nothing in this task is wrong. It does legitimate work at its own
 * priority. Whether that work delays High depends only on the kind of lock
 * Low and High share, which is the point of the exercise.
 * ========================================================================= */
static void med_task(void *argument)
{
    (void)argument;
    TickType_t wake  = wait_for_first_cycle(MED_OFFSET_MS);
    uint32_t   cycle = 0U;

    for (;;)
    {
        cycle++;
        busy_work_ms(MED_WORK_MS);
        s_med_done_at    = xTaskGetTickCount();
        s_med_done_cycle = cycle;

        vTaskDelayUntil(&wake, pdMS_TO_TICKS(CYCLE_MS));
    }
}

/* =========================================================================
 * high_task  (priority 3): the urgent task that needs the lock briefly
 *
 * Measures how long its take blocks, then reports. It prints after giving
 * the lock back, never while holding it: console_printf() takes the console
 * mutex, and holding one lock while waiting for another is how deadlocks
 * start.
 * ========================================================================= */
static void high_task(void *argument)
{
    (void)argument;
    TickType_t wake  = wait_for_first_cycle(HIGH_OFFSET_MS);
    uint32_t   cycle = 0U;
    uint32_t   worst[2] = { 0U, 0U };   /* worst wait, per lock_kind_t */

    for (;;)
    {
        cycle++;

        /* Low chose this cycle's lock 10 ms ago; read the choice once. */
        const lock_kind_t kind = s_cycle_kind;

        /* The wait is the time between asking and getting, in ticks. */
        const TickType_t asked = xTaskGetTickCount();
        (void)xSemaphoreTake(s_lock, portMAX_DELAY);
        const TickType_t got = xTaskGetTickCount();
        busy_work_ms(HIGH_HOLD_MS);
        (void)xSemaphoreGive(s_lock);

        const uint32_t waited = (uint32_t)(got - asked);
        if (waited > worst[kind])
        {
            worst[kind] = waited;
        }
        /* Did Med complete its whole 200 ms while High was waiting? */
        const int med_first = ((s_med_done_cycle == cycle) &&
                               ((TickType_t)(got - s_med_done_at) < (TickType_t)pdMS_TO_TICKS(CYCLE_MS))) ? 1 : 0;

        console_printf("cycle %3lu  %s  High waited %3lu ms (worst %3lu)  "
                       "Low held it at priority %lu  Med finished first: %s\r\n",
                       (unsigned long)cycle, kind_name(kind),
                       (unsigned long)waited, (unsigned long)worst[kind],
                       (unsigned long)s_low_prio_holding,
                       (med_first != 0) ? "yes" : "no");

        vTaskDelayUntil(&wake, pdMS_TO_TICKS(CYCLE_MS));
    }
}

/* =========================================================================
 * button_task  (priority 4)
 *
 * Runs first after the scheduler starts, because it outranks everything:
 * calibrate busy_work while no other task can run, fix the shared epoch,
 * then serve B1 for the rest of the program.
 * ========================================================================= */
static void button_task(void *argument)
{
    (void)argument;
    busy_work_calibrate();

    /* The first cycle starts 500 ms from now, which leaves time for the
     * banner to print and for Low, Med, and High to reach
     * wait_for_first_cycle() before their first deadline. */
    s_epoch = xTaskGetTickCount() + pdMS_TO_TICKS(EPOCH_DELAY_MS);
    console_printf("busy_work calibrated: %lu loops per ms. Lock: binary semaphore. "
                   "Press B1 to switch.\r\n",
                   (unsigned long)busy_work_loops_per_ms());

    for (;;)
    {
        if (rtos_button_wait_press(portMAX_DELAY) == 0)
        {
            continue;
        }
        /* Only a request: Low applies it at the start of the next cycle,
         * when nobody holds either lock. Swapping s_lock mid-cycle could
         * leave Low giving a different lock from the one it took. */
        s_next_kind = (s_next_kind == LOCK_MUTEX) ? LOCK_BINARY_SEMAPHORE : LOCK_MUTEX;
        console_printf("[B1] from the next cycle the lock is a %s\r\n", kind_name(s_next_kind));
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

    const uart_config_t uart = { .baud = 115200U };
    if (uart2_init(&uart) != UART_OK)
    {
        Error_Handler();
    }
    if ((console_init() != 0) || (rtos_button_init() != 0))
    {
        Error_Handler();
    }

    /* A binary semaphore is created empty; give it once so the first take
     * succeeds, the way a lock is expected to start. A mutex is created
     * available. */
    s_bsem  = xSemaphoreCreateBinary();
    s_mutex = xSemaphoreCreateMutex();
    if ((s_bsem == NULL) || (s_mutex == NULL))
    {
        Error_Handler();
    }
    (void)xSemaphoreGive(s_bsem);
    s_lock = s_bsem;

    /* Names for the debugger: STM32CubeIDE's FreeRTOS Task List and
     * Semaphore views show "bin_sem" and "mutex" instead of addresses. In
     * mutex mode, pause while Low holds the lock and High waits: the Task
     * List shows High BLOCKED on "mutex" and Low at Priority 1/3, the
     * priority it inherited from High. */
    vQueueAddToRegistry(s_bsem,  "bin_sem");
    vQueueAddToRegistry(s_mutex, "mutex");

    console_write("\r\nChapter 8 - Exercise 8.3b: priority inversion (VCP)\r\n");

    if ((xTaskCreate(low_task,    "Low",    TASK_STACK_WORDS, NULL, PRIO_LOW,    NULL) != pdPASS) ||
        (xTaskCreate(med_task,    "Med",    TASK_STACK_WORDS, NULL, PRIO_MED,    NULL) != pdPASS) ||
        (xTaskCreate(high_task,   "High",   TASK_STACK_WORDS, NULL, PRIO_HIGH,   NULL) != pdPASS) ||
        (xTaskCreate(button_task, "Button", TASK_STACK_WORDS, NULL, PRIO_BUTTON, NULL) != pdPASS))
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
