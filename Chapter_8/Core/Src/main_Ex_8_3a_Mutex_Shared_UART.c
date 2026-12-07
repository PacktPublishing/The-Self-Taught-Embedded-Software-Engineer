/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    main_Ex_8_3a_Mutex_Shared_UART.c
 * @author  Renato Soriano
 * @brief   Chapter 8 - Exercise 8.3a: two tasks share the UART; a mutex keeps
 *          their lines whole. B1 switches the mutex on and off through a
 *          binary semaphore given from the EXTI interrupt   [VCP build]
 *
 * @target  STM32F446RE - Nucleo-F446RE (ARM Cortex-M4)
 * @board   B1 on PC13 (on-board). No wiring.
 * @output  Serial terminal on the ST-Link VCP at 115200 8N1
 *
 * @details Two reporter tasks, A and B, at the same priority. Each builds a
 *          51-character line and sends it, sleeps a few milliseconds, and
 *          repeats. At 115200 baud one line keeps the UART busy for about
 *          4.4 ms, four to five ticks, and the tasks sleep 7 and 11 ms, so
 *          they are often both ready at once.
 *
 *          The program starts with no lock. When two tasks of equal priority
 *          are both ready, FreeRTOS time-slices: at every tick it switches to
 *          the other one. Polled transmit does not block, so A is still in
 *          the middle of its line when the tick hands the CPU to B, and B
 *          starts its own line on top. The terminal shows fragments of both,
 *          about 11 characters at a time (one tick at 86.8 us per character).
 *          Exercise 8.2 showed the same damage caused by preemption; this is
 *          the equal-priority version of it.
 *
 *          Press B1 and every line goes through console_write() instead,
 *          which takes a FreeRTOS mutex for the whole line. A task that finds
 *          the mutex taken moves to the Blocked state until the holder gives
 *          it back. Lines arrive whole, and each one reports how long its
 *          sender waited for the previous line: that wait, up to one line
 *          time, is the price of mutual exclusion. Press B1 again to see the
 *          damage come back.
 *
 *          The button path is Section 8.3's other lesson, ISR-to-task
 *          signaling. rtos_button.c gives a binary semaphore from the EXTI
 *          callback; the button task, at priority 3, blocks on it. The
 *          printed wake latency is the time from the falling edge to the
 *          button task running: the give marked it ready, and
 *          portYIELD_FROM_ISR() switched to it as the interrupt returned.
 *
 *          Try this: in rtos_button.c, comment out the NVIC_SetPriority()
 *          line and rebuild. The first press now freezes the program. Pause
 *          the debugger: it stops in the configASSERT() loop inside
 *          vPortValidateInterruptPriority() in port.c, and the Debug view's
 *          call stack leads back through xQueueGiveFromISR() (the
 *          function behind the xSemaphoreGiveFromISR() macro) to
 *          on_b1_edge(). A FromISR call came from an interrupt at priority 0,
 *          above the line FreeRTOS allows (5). Put the line back.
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
#include "console.h"
#include "rtos_button.h"
#include "cycle_counter.h"
#include "itm_debug.h"
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* What each reporter task is told when it is created. */
typedef struct
{
    char     tag;          /* 'A' or 'B', the first character of every line */
    uint32_t pause_ms;     /* sleep between lines                            */
} reporter_cfg_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Both reporters share one priority on purpose: equal-priority tasks are
 * where time slicing, rather than preemption, cuts lines apart. The button
 * task outranks them so a press is handled at once, even while both
 * reporters are busy. */
#define PRIO_REPORTER       (tskIDLE_PRIORITY + 2U)
#define PRIO_BUTTON         (tskIDLE_PRIORITY + 3U)
#define REPORTER_STACK      (256U)      /* words: 80-byte line + snprintf() */
#define BUTTON_STACK        (256U)      /* words: console_printf() call    */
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
/* 0: reporters call the UART driver directly. 1: through the mutex. Written
 * only by the button task, read by the reporters; a byte store is atomic. */
static volatile uint8_t s_use_mutex = 0U;

/* Task parameters must outlive the task, so they are static, not locals of
 * app_init(): the scheduler starts after app_init() has returned. */
/* The pauses (7 and 11 ms) share no common factor, so the two tasks drift
 * in and out of step and keep colliding at different points in a line. */
static const reporter_cfg_t s_cfg_a = { 'A', 7U };
static const reporter_cfg_t s_cfg_b = { 'B', 11U };
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
void StartDefaultTask(void *argument);

/* USER CODE BEGIN PFP */
static void reporter_task(void *argument);
static void button_task(void *argument);
static void app_init(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* =========================================================================
 * reporter_task  (two instances, priority 2)
 *
 * One function, two tasks: the parameter tells each instance who it is. In
 * no-lock mode it calls uart2_write_string(), exactly like Exercise 8.2. In
 * mutex mode it calls console_write(), which holds the console mutex for
 * the whole line and returns how long it had to wait for it. The void *
 * parameter is fixed by FreeRTOS's TaskFunction_t type.
 * ========================================================================= */
/* cppcheck-suppress constParameterCallback */
static void reporter_task(void *argument)
{
    /* Recover the configuration this instance was created with. Everything
     * below is a local, on this instance's own stack, so the two instances
     * share the code but none of these variables. */
    const reporter_cfg_t *cfg = (const reporter_cfg_t *)argument;
    uint32_t   count     = 0U;          /* lines sent by this instance      */
    TickType_t last_wait = 0U;          /* wait reported on the next line   */
    char       line[80];

    for (;;)
    {
        count++;
        (void)snprintf(line, sizeof(line),
                       "%c: ABCDEFGHIJKLMNOPQRSTUVWXYZ n=%05lu waited %lu ms\r\n",
                       cfg->tag, (unsigned long)count, (unsigned long)last_wait);

        /* One read of the mode per line, so a press never switches modes in
         * the middle of a line. */
        if (s_use_mutex != 0U)
        {
            last_wait = console_write(line);        /* whole line or nothing */
        }
        else
        {
            (void)uart2_write_string(line);         /* can be cut by a tick */
            last_wait = 0U;
        }

        /* Block for a few milliseconds so the other reporter, and the idle
         * task, get the CPU between lines. */
        vTaskDelay(pdMS_TO_TICKS(cfg->pause_ms));
    }
}

/* =========================================================================
 * button_task  (priority 3)
 *
 * Blocked on the button semaphore almost all the time. Each confirmed press
 * flips the mode and says so through the console.
 * ========================================================================= */
static void button_task(void *argument)
{
    (void)argument;
    for (;;)
    {
        /* portMAX_DELAY: no timeout, wait as long as it takes. The task is
         * Blocked the whole time and costs nothing. */
        if (rtos_button_wait_press(portMAX_DELAY) == 0)
        {
            continue;                              /* release bounce */
        }

        /* Flip the mode. Only this task writes s_use_mutex, so there is no
         * read-modify-write race to worry about. */
        s_use_mutex = (s_use_mutex != 0U) ? (uint8_t)0U : (uint8_t)1U;

        /* console_printf() always takes the mutex, so this announcement
         * arrives whole even in no-lock mode. The reporters may still cut
         * into the lines around it, because they bypass the lock. */
        console_printf("\r\n[B1] woke %lu us after the edge. Console lock now %s\r\n",
                       (unsigned long)rtos_button_wake_latency_us(),
                       (s_use_mutex != 0U) ? "ON: mutex, whole lines" : "OFF: lines can be cut");
    }
}

/* =========================================================================
 * app_init
 *
 * Order: clock check, cycle counter (the button ISR timestamps with it),
 * UART, console mutex and button semaphore, then the tasks. The mutex and
 * the semaphore must exist before any task or interrupt can use them.
 * ========================================================================= */
static void app_init(void)
{
    if ((HAL_RCC_GetPCLK1Freq() != APB1_CLOCK_HZ) ||
        (HAL_RCC_GetPCLK2Freq() != APB2_CLOCK_HZ))
    {
        Error_Handler();
    }

    cycle_counter_init();                    /* for the button wake latency */

    const uart_config_t uart = { .baud = 115200U };
    if (uart2_init(&uart) != UART_OK)
    {
        Error_Handler();
    }
    if ((console_init() != 0) || (rtos_button_init() != 0))
    {
        Error_Handler();
    }

    console_write("\r\nChapter 8 - Exercise 8.3a: two tasks, one UART (VCP)\r\n"
                  "Console lock is OFF. Press B1 to switch the mutex on and off.\r\n");

    /* One function, two tasks, two parameters. The (void *) cast drops the
     * const that xTaskCreate()'s signature cannot carry; reporter_task()
     * puts it back immediately (a MISRA Rule 11.8 departure forced by the
     * FreeRTOS API). */
    if ((xTaskCreate(reporter_task, "Reporter A", REPORTER_STACK, (void *)&s_cfg_a,
                     PRIO_REPORTER, NULL) != pdPASS) ||
        (xTaskCreate(reporter_task, "Reporter B", REPORTER_STACK, (void *)&s_cfg_b,
                     PRIO_REPORTER, NULL) != pdPASS) ||
        (xTaskCreate(button_task, "Button", BUTTON_STACK, NULL,
                     PRIO_BUTTON, NULL) != pdPASS))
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
