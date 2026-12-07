/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    main.h
 * @author  Renato Soriano
 * @brief   Chapter 8 - main.h of the STM32CubeMX-generated Chapter_8 project,
 *          with the clock constants the book's drivers need
 *
 * @details STM32CubeMX writes this file when it generates the project. The
 *          only lines added by hand sit between USER CODE BEGIN EC and USER
 *          CODE END EC, so they survive every regeneration of the .ioc.
 *
 *          Why they are needed: the register-level drivers carried over from
 *          Chapters 4 to 7 (UART, I2C, ADC trigger) compute baud rates and
 *          timer periods from APB1_CLOCK_HZ. In those chapters main.h was a
 *          small hand-written header that defined it. In this chapter main.h
 *          belongs to STM32CubeMX, so the three constants move into a USER
 *          CODE block instead. Do not copy the Chapter 7 main.h over this one:
 *          it drops the HAL include that the generated files depend on.
 *
 *          The values assume the clock tree set in the .ioc: SYSCLK from the
 *          16 MHz HSI, AHB, APB1, and APB2 prescalers all at 1. Every
 *          main_Ex_8_*.c checks this at startup with HAL_RCC_GetPCLK1Freq()
 *          and stops in Error_Handler() if the .ioc and these lines disagree.
 ******************************************************************************
 */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */
/* Bus clocks the Chapter 4 to 7 drivers derive their timing from. They must
 * match SystemClock_Config(): HSI 16 MHz, every bus prescaler at 1.
 *   SYSTEM_CLOCK_HZ  core and AHB clock: cycle counter, SysTick, FreeRTOS
 *                    tick (configCPU_CLOCK_HZ reads SystemCoreClock, which
 *                    is the same 16 MHz)
 *   APB1_CLOCK_HZ    peripheral clock of USART2, I2C1, SPI2, and TIM2.
 *                    TIM2 runs at this rate because the APB1 prescaler is 1
 *                    (with a prescaler above 1, timers run at twice PCLK1)
 *   APB2_CLOCK_HZ    peripheral clock of ADC1 and SYSCFG
 * Anything outside the USER CODE blocks of this file, comments included, is
 * rewritten by STM32CubeMX at every regeneration. */
#define SYSTEM_CLOCK_HZ     (16000000UL)
#define APB1_CLOCK_HZ       (16000000UL)   /* USART2, I2C1, SPI2, TIM2 */
#define APB2_CLOCK_HZ       (16000000UL)   /* ADC1, SYSCFG             */
/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define B1_Pin GPIO_PIN_13
#define B1_GPIO_Port GPIOC
#define USART_TX_Pin GPIO_PIN_2
#define USART_TX_GPIO_Port GPIOA
#define USART_RX_Pin GPIO_PIN_3
#define USART_RX_GPIO_Port GPIOA
#define LD2_Pin GPIO_PIN_5
#define LD2_GPIO_Port GPIOA
#define TMS_Pin GPIO_PIN_13
#define TMS_GPIO_Port GPIOA
#define TCK_Pin GPIO_PIN_14
#define TCK_GPIO_Port GPIOA
#define SWO_Pin GPIO_PIN_3
#define SWO_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
