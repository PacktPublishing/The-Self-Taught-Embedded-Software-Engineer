/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    main_Ex_8_1_Hello_FreeRTOS.c
 * @author  Renato Soriano
 * @brief   Chapter 8 - Exercise 8.1: Hello FreeRTOS, two LED tasks blinking
 *          at different rates   [VCP build]
 *
 * @target  STM32F446RE - Nucleo-F446RE (ARM Cortex-M4)
 * @board   LD2 on PA5 (on-board). PA6 needs no hardware: the slow task's
 *          "LED" is watched in the STM32CubeIDE SWV Data Trace Timeline
 *          Graph (see below). An LED with a 330 ohm resistor to GND, or a
 *          logic-analyzer probe, on PA6 shows the same signal physically.
 * @output  Serial terminal on the ST-Link VCP at 115200 8N1, and the SWV
 *          Data Trace Timeline Graph
 *
 * @details This is the first project in the book where STM32CubeMX generates
 *          more than a clock tree: the .ioc adds the FREERTOS middleware
 *          (CMSIS_V2 interface) and moves the HAL time base from SysTick to
 *          TIM7, because FreeRTOS takes SysTick for its own tick. Everything
 *          outside the USER CODE blocks is what STM32CubeMX generated; the
 *          exercise lives inside them.
 *
 *          Two tasks, each an endless loop that toggles a pin and then calls
 *          vTaskDelay(). That call is the whole point of the exercise. It
 *          does not spin like Chapter 4's crude_delay(): it moves the task to
 *          the Blocked state, and the scheduler hands the CPU to whichever
 *          ready task has the highest priority. When neither LED task is
 *          ready, only priority-0 code runs: the idle task and the book's
 *          idle meter (idle_meter.c), which counts how much of that spare
 *          time it gets.
 *
 *              task       pin   half-period   priority   stack
 *              LED_fast   PA5   250 ms        1          128 words
 *              LED_slow   PA6   1000 ms       1          256 words
 *
 *          LED_slow also prints one status line per toggle: the tick count
 *          (1 tick = 1 ms, configTICK_RATE_HZ = 1000), how many times each
 *          task has toggled its pin, and how many idle-meter passes happened
 *          in the last second. That last number is large because two tasks
 *          that sleep almost all the time leave the CPU almost entirely idle.
 *
 *          Watch the tick column. Each line lands about 7 ms more than one
 *          second after the one before, and the error adds up. vTaskDelay()
 *          counts from the moment it is called, and LED_slow calls it only
 *          after spending about 7 ms sending its line (about 85 characters
 *          at 115200 baud). Exercise 8.2 uses
 *          vTaskDelayUntil(), which counts from the previous wake-up instead.
 *
 *          Only LED_slow prints. Two tasks writing to one UART at once is a
 *          problem with a name, and Section 8.3 solves it.
 *
 *          Seeing both "LEDs" with one LED on the board. Each task also
 *          stores its pin level in a variable of its own, s_fast_level and
 *          s_slow_level. The Cortex-M4's data watchpoint unit (DWT) can
 *          report every write to up to four addresses over the same SWO pin
 *          the ITM console uses, and STM32CubeIDE plots those writes against
 *          time. In the debug session, open the SWV settings (the wrench in
 *          the SWV view), enable Comparator 0 on s_fast_level and Comparator
 *          1 on s_slow_level with Access = Write, Size = Byte, and Generate =
 *          Data Value, keep timestamps on, then open Window > Show View > SWV
 *          > SWV Data Trace Timeline Graph and press its red Start Trace
 *          button before resuming. Size must be Byte: the linker usually
 *          places the two variables in neighboring bytes, so a Word
 *          comparator on one also matches the other's writes and the two
 *          waves merge. Two square waves appear: 250 ms per level for
 *          LED_fast and 1000 ms for LED_slow. If the
 *          comparator field does not accept a name, enter the variable's
 *          address from the Expressions view instead.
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
#include "gpio_driver.h"
#include "uart_driver_dma.h"
#include "idle_meter.h"
#include "itm_debug.h"
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LED_FAST_PORT       GPIOA
#define LED_FAST_PIN        (5U)       /* LD2 */
#define LED_SLOW_PORT       GPIOA
#define LED_SLOW_PIN        (6U)       /* watched in SWV; LED optional */

#define FAST_HALF_PERIOD_MS (250U)
#define SLOW_HALF_PERIOD_MS (1000U)

/* Stack depths are in words (4 bytes each), not bytes. The fast task only
 * toggles a pin; the slow one formats a line with snprintf(), which needs
 * a few hundred bytes of stack on its own. */
#define LED_FAST_STACK_WORDS  (128U)
#define LED_SLOW_STACK_WORDS  (256U)
#define LED_TASK_PRIORITY     (tskIDLE_PRIORITY + 1U)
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
/* Toggle counts, each written by one task and read by LED_slow. A 32-bit
 * aligned store is atomic on this core, so no lock is needed; volatile keeps
 * the reader from using a stale copy. Also handy in the Live Expressions
 * view while the program runs. */
static volatile uint32_t s_fast_toggles = 0U;
static volatile uint32_t s_slow_toggles = 0U;

/* Current level of each "LED", 1 = on. Each has exactly one writer, its own
 * task, and lives at a fixed address so the SWV data trace can watch it.
 * volatile makes every write a real store, which is what the DWT
 * comparator sees: without it the compiler could keep the level in a
 * register and the timeline would stay flat. */
static volatile uint8_t s_fast_level = 0U;
static volatile uint8_t s_slow_level = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
void StartDefaultTask(void *argument);

/* USER CODE BEGIN PFP */
static void led_fast_task(void *argument);
static void led_slow_task(void *argument);
static void app_init(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* =========================================================================
 * led_fast_task
 *
 * The canonical FreeRTOS task shape: set up once, then loop forever, and
 * block somewhere in every pass. A task function must never return; if it
 * ever runs out of work it deletes itself instead.
 *
 * argument  the pvParameters value given to xTaskCreate(); NULL here. One
 *           function can serve several tasks by passing each a different
 *           argument, which this exercise does not need.
 *
 * Each task keeps its LED level in a variable of its own and writes it with
 * gpio_write_pin(), which goes through BSRR and changes only its own pin.
 * The Chapter 4 gpio_toggle_pin() is a read-modify-write of GPIOA->ODR, and
 * PA5 and PA6 share that register. If the scheduler switched tasks between
 * one task's read and its write, the write would put back the other LED's
 * old level. Two tasks on one port make ODR a shared resource, the theme
 * of Section 8.3, and BSRR removes the sharing instead of locking it.
 * ========================================================================= */
static void led_fast_task(void *argument)
{
    (void)argument;

    for (;;)
    {
        /* Flip the level, then drive the pin from it. The store to
         * s_fast_level is the event the SWV timeline plots. */
        s_fast_level = (s_fast_level != 0U) ? (uint8_t)0U : (uint8_t)1U;
        gpio_write_pin(LED_FAST_PORT, LED_FAST_PIN, (s_fast_level != 0U) ? GP_HIGH : GP_LOW);
        s_fast_toggles++;

        /* vTaskDelay() moves this task to the Blocked state for 250 ticks.
         * The scheduler immediately runs something else (the other LED
         * task, or the idle task), and the tick interrupt makes this task
         * Ready again when the time is up. */
        vTaskDelay(pdMS_TO_TICKS(FAST_HALF_PERIOD_MS));   /* Blocked, not spinning */
    }
}

/* =========================================================================
 * led_slow_task
 *
 * Same shape, slower, plus one status line per toggle. pdMS_TO_TICKS()
 * converts milliseconds to ticks, so the code keeps working if
 * configTICK_RATE_HZ ever changes.
 * ========================================================================= */
static void led_slow_task(void *argument)
{
    (void)argument;
    uint32_t idle_before = idle_meter_count();

    /* The line buffer is a local, so it lives on this task's stack. That is
     * why LED_slow gets 256 words and LED_fast only 128: 112 bytes here,
     * plus what snprintf() itself uses, must fit. */
    char line[112];

    for (;;)
    {
        s_slow_level = (s_slow_level != 0U) ? (uint8_t)0U : (uint8_t)1U;
        gpio_write_pin(LED_SLOW_PORT, LED_SLOW_PIN, (s_slow_level != 0U) ? GP_HIGH : GP_LOW);
        s_slow_toggles++;

        /* Idle passes since the previous line, about one second ago. The
         * unsigned subtraction stays correct when the counter wraps. */
        const uint32_t idle_now = idle_meter_count();
        (void)snprintf(line, sizeof(line),
                       "tick %6lu ms | LED_fast %4lu toggles | LED_slow %3lu toggles | idle meter %lu/s\r\n",
                       (unsigned long)xTaskGetTickCount(),
                       (unsigned long)s_fast_toggles,
                       (unsigned long)s_slow_toggles,
                       (unsigned long)(idle_now - idle_before));
        idle_before = idle_now;

        /* Polled send, about 7.5 ms for this line. Safe without a lock only
         * because no other task prints in this exercise. */
        (void)uart2_write_string(line);

        /* Counts 1000 ms from NOW, after the send, which is why the tick
         * column drifts by the send time on every line (see the header). */
        vTaskDelay(pdMS_TO_TICKS(SLOW_HALF_PERIOD_MS));
    }
}

/* =========================================================================
 * app_init
 *
 * Runs once in main(), before the scheduler starts. Order matters:
 * peripherals first, tasks last. From the first FreeRTOS object created
 * (here, the first xTaskCreate(); in later exercises, often a mutex) until
 * osKernelStart(), FreeRTOS keeps every interrupt whose priority value is 5
 * or higher masked, and that includes the HAL's own TIM7 tick (15), so any
 * code that waits on HAL_GetTick() must run before that first object is
 * created. The reason is deliberate: object creation enters a kernel
 * critical section, and before the scheduler runs the port leaves the mask
 * in place on exit, so no interrupt can call into a kernel that is not yet
 * running. osKernelStart() clears it.
 * ========================================================================= */
static void app_init(void)
{
    /* The drivers carried from Chapters 4 to 7 compute their timing from the
     * constants in main.h. Stop here if the .ioc clock tree disagrees. */
    if ((HAL_RCC_GetPCLK1Freq() != APB1_CLOCK_HZ) ||
        (HAL_RCC_GetPCLK2Freq() != APB2_CLOCK_HZ))
    {
        Error_Handler();
    }

    /* Both LED pins as push-pull outputs, low speed (no fast edges needed
     * for a blink). The slow LED reuses the same settings on another pin. */
    const gpio_config_t led = {
        .pin = LED_FAST_PIN, .mode = GP_MODE_OUTPUT, .otype = GP_OTYPE_PUSHPULL,
        .pull = GP_PULL_NONE, .af = GP_AF_NONE, .speed = GP_SPEED_LOW
    };
    gpio_init(LED_FAST_PORT, &led);
    gpio_config_t led2 = led;
    led2.pin = LED_SLOW_PIN;
    gpio_init(LED_SLOW_PORT, &led2);

    const uart_config_t uart = { .baud = 115200U };
    if (uart2_init(&uart) != UART_OK)
    {
        Error_Handler();
    }
    (void)uart2_write_string("\r\nChapter 8 - Exercise 8.1: Hello FreeRTOS, two LED tasks (VCP)\r\n");

    /* xTaskCreate(function, name, stack depth in words, parameter, priority,
     * handle). It allocates the task's stack and control block from the
     * FreeRTOS heap (TOTAL_HEAP_SIZE in the .ioc) and returns pdPASS only if
     * both fit. The name shows up in the debugger's FreeRTOS views. */
    /* Same priority for both: neither preempts the other. If both are Ready
     * at the same tick, the scheduler time-slices between them, one tick
     * each, until they block again. */
    if (xTaskCreate(led_fast_task, "LED_fast", LED_FAST_STACK_WORDS, NULL,
                    LED_TASK_PRIORITY, NULL) != pdPASS)
    {
        Error_Handler();
    }
    if (xTaskCreate(led_slow_task, "LED_slow", LED_SLOW_STACK_WORDS, NULL,
                    LED_TASK_PRIORITY, NULL) != pdPASS)
    {
        Error_Handler();
    }

    /* The spare-CPU gauge: one more task, at the idle task's priority. */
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
  /* Reached if a HAL init call, the clock check, the UART, or a task
   * creation fails. The message goes to SWV ITM because the UART may be the
   * part that failed. */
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
