/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"
#include "adc.h"
#include "dma.h"
#include "fdcan.h"
#include "iwdg.h"
#include "usart.h"
#include "spi.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// MARK: #defines
#define INV_TWO_PI 6.28318530718f
#define INV_PHASE_SHIFT_120_RAD 2.09439510239f
#define INV_PHASE_SHIFT_240_RAD 4.18879020479f
#define INV_MODULATION_MAX                                                                         \
    0.7f // max duty cycle (max - min) of the square wave, max is 1.0, but don't go over 0.9
#define INV_MODULATION_RAMP_STEP 0.0001f
#define INV_OUTPUT_FREQ_HZ 2.0f
#define INV_MAX_DUTY_CYCLE 1.0f // Max duty cycle; if it is over 1.0, it causes overflow
#define DELAY_MS 1              // Delay in ms for main loop update rate
#define ADC_BUFFER_SIZE 32U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
// MARK: Private Var
static float g_phase_rad = 0.0f;        // Current electrical angle in radians
static float g_modulation_index = 0.0f; // PWM duty cycle (0.0 to 1.0), starts at 0 for ramp-up
// static uint8_t spi_rx_buffer[4];        // 4 bytes, 32bits for a float
static volatile uint16_t adc_buf[ADC_BUFFER_SIZE];
static volatile uint16_t adc_latest = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */
static void Inverter_StartPwmOutputs(void);
static void Inverter_UpdateSineDuty(float electrical_angle_rad, float modulation_index);
// void HAL_SPI_RxCpltCallback(SPI_HandleTypeDef *hspi);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// MARK: User Funcs

// void HAL_SPI_RxCpltCallback(SPI_HandleTypeDef *hspi){
//   if(hspi->Instance == SPI1) {
//     memcpy(&g_phase_rad, spi_rx_buffer, sizeof(float)); // Copy received bytes into g_phase_rad
//     HAL_SPI_Receive_IT(&hspi1, spi_rx_buffer, sizeof(float)); // Restart SPI receive in interrupt
//     mode
//   }
// }

static uint32_t Inverter_ClampCompare(
    float duty_cycle
) { // clamps duty cycle to max and converts to timer compare value
    const float clamped_mod = fminf(fmaxf(duty_cycle, 0.0f), INV_MAX_DUTY_CYCLE);
    return (uint32_t)(clamped_mod * htim1.Init.Period);
}

static void Inverter_StartPwmOutputs(void) {
    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    } // Start complementary output for channel 1

    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2) != HAL_OK) {
        Error_Handler();
    } // Start complementary output for channel 2

    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3) != HAL_OK) {
        Error_Handler();
    } // Start complementary output for channel 1
}

static void Inverter_UpdateSineDuty(float electrical_angle_rad, float modulation_index) {
    const float m =
        fminf(fmaxf(modulation_index, 0.0f), INV_MODULATION_MAX); // Clamp modulation index to max
    // Function for duty cycle: D = 0.5 + 0.5 * m * sin(wt) for each phase, where m is modu. index
    // and wd is elec. angle
    const float duty_a = 0.5f + 0.5f * m * sinf(electrical_angle_rad);
    const float duty_b = 0.5f + 0.5f * m * sinf(electrical_angle_rad + INV_PHASE_SHIFT_120_RAD);
    const float duty_c = 0.5f + 0.5f * m * sinf(electrical_angle_rad + INV_PHASE_SHIFT_240_RAD);

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, Inverter_ClampCompare(duty_a));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, Inverter_ClampCompare(duty_b));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, Inverter_ClampCompare(duty_c));
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
    // MARK: Main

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
  MX_DMA_Init();
  MX_TIM1_Init();
  MX_SPI1_Init();
  MX_IWDG_Init();
  MX_ADC1_Init();
  MX_LPUART1_UART_Init();
  MX_FDCAN1_Init();
  /* USER CODE BEGIN 2 */
    Inverter_StartPwmOutputs(); // Start PWM outputs before entering main loop

    if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buf, ADC_BUFFER_SIZE) != HAL_OK) {
        Error_Handler();
    }
    // HAL_SPI_Receive_IT(&hspi1, spi_rx_buffer, sizeof(float)); // Starts SPI receive for
    // interrupts

  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();  /* Call init function for freertos objects (in cmsis_os2.c) */
  MX_FREERTOS_Init();

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
    // MARK: While Loop
    while (1) {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
        // simulate phase angle
        const float dtime_s = 0.001f; // delta time, 1ms update interval
        g_phase_rad += INV_TWO_PI * INV_OUTPUT_FREQ_HZ *
                       dtime_s; // Increment phase based on desired output frequency
        if (g_phase_rad >= INV_TWO_PI) {
            g_phase_rad -= INV_TWO_PI;
        } // Wrap phase to [0, 2*pi]

        // // Blocking receive from SPI
        // HAL_SPI_Receive(&hspi1, spi_rx_buffer, sizeof(float), HAL_MAX_DELAY); // Receive 4
        // bytes (32 bits) from SPI memcpy(&g_phase_rad, spi_rx_buffer, sizeof(float)); // Copy
        // received bytes into g_phase_rad
        static uint32_t last_time = 0;
        uint32_t now = HAL_GetTick();

        if ((now - last_time) >= 100u) {
            last_time = now;

            char message[32];
            unsigned sample = adc_latest;
            int length = snprintf(message, sizeof(message), "ADC: %u\r\n", sample);
            if (length > 0 && length < (int)sizeof(message)) {
                HAL_UART_Transmit(&hlpuart1, (uint8_t *)message, (uint16_t)length, 10);
            }
        }

        // ramp up modulation index to max for smooth startup
        if (g_modulation_index < INV_MODULATION_MAX) { // Ramp up modulation index to max
            g_modulation_index += INV_MODULATION_RAMP_STEP;
            if (g_modulation_index > INV_MODULATION_MAX) { // Clamp to max
                g_modulation_index = INV_MODULATION_MAX;
            }
        }

        Inverter_UpdateSineDuty(g_phase_rad, g_modulation_index); // Update PWM duty cycle
        HAL_IWDG_Refresh(&hiwdg);
        HAL_Delay(DELAY_MS); // Delay 1ms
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 64;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV4;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  HAL_RCC_MCOConfig(RCC_MCO_PG10, RCC_MCO1SOURCE_LSI, RCC_MCODIV_1);
}

/* USER CODE BEGIN 4 */
// MARK: ADC CBs

// Gets called when the buf is half full
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc) {
    if (hadc->Instance == ADC1) {
        adc_latest = adc_buf[ADC_BUFFER_SIZE / 2 - 1];
    }
}

// Gets called when the buf is full
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc) {
    if (hadc->Instance == ADC1) {
        adc_latest = adc_buf[ADC_BUFFER_SIZE - 1];
    }
}
/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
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
    /* User can add his own implementation to report the HAL error return state */
    __disable_irq();
    while (1) {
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
    /* User can add his own implementation to report the file name and line number,
       ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
