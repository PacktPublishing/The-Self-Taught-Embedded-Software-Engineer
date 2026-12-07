/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    main_Ex_8_6_Capstone_DAQ.c
 * @author  Renato Soriano
 * @brief   Chapter 8 - Exercise 8.6 (capstone): a multi-sensor data
 *          acquisition system that samples the ADC, the BME280, and the
 *          ADXL345, processes the data, and streams it over UART, all
 *          managed by FreeRTOS   [VCP build]
 *
 * @target  STM32F446RE - Nucleo-F446RE (ARM Cortex-M4)
 * @board   The Chapter 7 bench, unchanged:
 *            BME280   SPI2: SCK PB13, MISO PB14, MOSI PB15, CS PB12
 *            ADXL345  I2C1: SCL PB8, SDA PB9, 4.7 kohm pull-ups, address 0x53
 *            Potentiometer wiper on PA0 (A0)
 *            LD2 (PA5) alarm, B1 (PC13) threshold and hang test
 *            Optional heartbeat LED on PA6 (330 ohm to GND), as in 8.1
 * @output  Serial terminal on the ST-Link VCP at 115200 8N1
 *
 * @details This file does what main() does in a real product: bring every
 *          peripheral up through its driver, report what it found, and hand
 *          over to the tasks. The tasks, queues, timers, and event group are
 *          in daq_tasks.c, and the architecture is drawn in daq.h.
 *
 *          Drivers used, all unchanged from the chapter that built them:
 *            gpio_driver, exti_driver, iwdg_driver   Chapter 4
 *            spi_driver, i2c_driver, adxl345_i2c     Chapter 5
 *            bme280_spi (full T/P/H, blocking read)  Chapter 6
 *            dma_driver, adc_driver, uart_driver_dma, cycle_counter   Chapter 7
 *
 *          A missing sensor is reported and skipped, not fatal: its fields
 *          print as "--" and the rest of the system keeps running. That is
 *          a design decision worth noticing. Chapter 6 stopped in
 *          Error_Handler() when a sensor did not answer, which is right for a
 *          bring-up exercise and wrong for a system that is supposed to keep
 *          reporting what it can.
 *
 *          Things to try:
 *            - Tilt or shake the ADXL345: "motion" rises, "avg" follows more
 *              slowly, and LD2 lights when avg crosses "thr". It stays lit
 *              for 1 s after the last trip (one-shot software timer).
 *            - Press B1: the threshold steps 300, 600, 1000, 1500 mg, and
 *              the UI task reports how many microseconds after the edge it
 *              ran, even while the Sensor task was busy in its blocking read.
 *            - Hold B1 for 2 s: the Comm task hangs on purpose, the Monitor's
 *              health check fails, it stops feeding the watchdog, and the
 *              board resets. The banner after the reset says why.
 *            - Read the Monitor block every 5 s: stack high-water marks, heap,
 *              and every loss counter, all of which should stay at 0.
 *            - Set DAQ_DEMO_STACK_OVERFLOW to 1 in daq.h. A Greedy task
 *              overflows its stack into a painted guard area; the Monitor
 *              reports how far, and a breakpoint in the generated
 *              vApplicationStackOverflowHook() in freertos.c shows FreeRTOS
 *              catching it.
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
#include "daq.h"
#include "gpio_driver.h"
#include "spi_driver.h"
#include "i2c_driver.h"
#include "bme280_spi.h"
#include "adxl345_i2c.h"
#include "uart_driver_dma.h"
#include "iwdg_driver.h"
#include "console.h"
#include "rtos_button.h"
#include "cycle_counter.h"
#include "itm_debug.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Pins this file configures directly; the tasks in daq_tasks.c drive them. */
#define LED_PORT     GPIOA
#define LED_PIN      (5U)       /* LD2, the alarm output                  */
#define BEAT_PIN     (6U)       /* heartbeat, optional LED or probe point */
#define POT_PIN      (0U)       /* ADC1_IN0, potentiometer wiper          */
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

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
void StartDefaultTask(void *argument);

/* USER CODE BEGIN PFP */
static void app_init(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* =========================================================================
 * app_init
 *
 * Bring-up order: clocks check, pins, the console (so every later step can
 * report), the buses, then the sensors that ride on them, then the RTOS
 * objects. Everything here runs before the first task exists, so any wait
 * on a peripheral is still allowed to spin.
 *
 * None of these drivers waits on HAL_GetTick(), and that matters: from
 * console_init() on (the first FreeRTOS object, a mutex), the HAL's TIM7
 * tick is masked until the scheduler starts. The sensor drivers bound their
 * waits with loop counts here, and with the RTOS tick once daq_start() has
 * given the BME280 driver its time source.
 * ========================================================================= */
static void app_init(void)
{
    if ((HAL_RCC_GetPCLK1Freq() != APB1_CLOCK_HZ) ||
        (HAL_RCC_GetPCLK2Freq() != APB2_CLOCK_HZ))
    {
        Error_Handler();
    }
    cycle_counter_init();

    /* Pins owned by the application rather than by a driver. */
    const gpio_config_t out = {
        .pin = LED_PIN, .mode = GP_MODE_OUTPUT, .otype = GP_OTYPE_PUSHPULL,
        .pull = GP_PULL_NONE, .af = GP_AF_NONE, .speed = GP_SPEED_LOW
    };
    gpio_init(LED_PORT, &out);
    gpio_config_t beat = out;           /* same settings, another pin */
    beat.pin = BEAT_PIN;
    gpio_init(LED_PORT, &beat);
    const gpio_config_t pot = {
        .pin = POT_PIN, .mode = GP_MODE_ANALOG, .otype = GP_OTYPE_PUSHPULL,
        .pull = GP_PULL_NONE, .af = GP_AF_NONE, .speed = GP_SPEED_LOW
    };
    gpio_init(GPIOA, &pot);

    /* Console first, so the sensor bring-up below can report. */
    const uart_config_t uart = { .baud = 115200U };
    if ((uart2_init(&uart) != UART_OK) || (console_init() != 0) || (rtos_button_init() != 0))
    {
        Error_Handler();
    }
    console_write("\r\nChapter 8 - Exercise 8.6: multi-sensor data acquisition system (VCP)\r\n");
    /* RCC_CSR remembers why the chip last reset. After a hang test this
     * reports the watchdog, which is the evidence that the supervisor did
     * its job. */
    if (iwdg_caused_last_reset() != 0U)
    {
        console_write("Previous reset: the IWDG watchdog. A task stopped reporting in.\r\n");
    }

    /* Buses, then sensors. ~500 kHz SPI keeps the Chapter 5 captures valid. */
    const spi_config_t spi = { .mode = SPI_MODE0, .br = 4U };
    if (spi2_init(&spi) != SPI_OK)
    {
        Error_Handler();                 /* a bad argument, not a wiring fault */
    }
    i2c1_init();

    /* A sensor that does not answer is recorded, not fatal. The tasks skip
     * it and the records show "--" in its columns, so the rest of the
     * system still runs and reports. */
    daq_hw_status_t hw = { 0U, 0U };
    hw.bme280_ok = (bme280_init() == 0) ? 1U : 0U;
    if (hw.bme280_ok == 0U)
    {
        console_write("WARNING: BME280 not found on SPI2 (CS PB12, 3V3). Running without it.\r\n");
    }
    /* +/-4 g, full resolution (about 4 mg per count at any range), 100 Hz
     * output data rate, ten times faster than the pipeline reads it, so
     * every read gets a fresh value; motion of a hand-held board stays in
     * range. */
    const adxl_config_t acc = { .range = ADXL_RANGE_4G, .odr = ADXL_ODR_100HZ, .full_res = 1U };
    hw.adxl345_ok = (adxl345_init(&acc) == ADXL_OK) ? 1U : 0U;
    if (hw.adxl345_ok == 0U)
    {
        console_write("WARNING: ADXL345 not answering at 0x53 on I2C1 (pull-ups, SDO). Running without it.\r\n");
    }

    /* Queues, timers, event group, and the five tasks. Nothing runs until
     * osKernelStart() in main(). */
    if (daq_start(&hw) != 0)
    {
        Error_Handler();                 /* FreeRTOS heap too small */
    }
    console_write("Tilt the ADXL345 to trip LD2. B1: next threshold. Hold B1 2 s: hang test.\r\n");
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
