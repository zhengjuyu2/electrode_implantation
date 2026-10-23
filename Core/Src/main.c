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
#include "fdcan.h"
#include "i2c.h"
#include "spi.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "app_main.h"
#include "app_config.h"
#include "bsp_board.h"
#include "bsp_imu.h"
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#if APP_IMU_PRINT_TEST_ENABLE
static int s_imu_test_init_rc = BSP_ENODEV;
static uint32_t s_imu_test_last_ms;

static void imu_print_test_init(void)
{
  (void)bsp_board_init();
  printf("\r\nLSM6DSO print test: I2C1, probing 0x6A/0x6B\r\n");
  s_imu_test_init_rc = bsp_imu_init();
  s_imu_test_last_ms = bsp_millis();
  if (s_imu_test_init_rc != BSP_OK) {
    printf("LSM6DSO init failed: rc=%d\r\n", s_imu_test_init_rc);
    return;
  }
  printf("LSM6DSO init OK: WHO_AM_I=0x6C, ODR=104Hz, FS=2g/250dps\r\n");
  printf("Output: accel[mg] XYZ, gyro[mdps] XYZ; 1000mg=1g, 1000mdps=1dps\r\n");
}

static void imu_print_test_step(void)
{
  uint32_t now = bsp_millis();
  bsp_imu_motion_t sample;
  int32_t accel_mg[3];
  int32_t gyro_mdps[3];
  int rc;

  bsp_delay_ms(1u);
  if (s_imu_test_init_rc != BSP_OK ||
      (uint32_t)(now - s_imu_test_last_ms) < APP_IMU_PRINT_PERIOD_MS) {
    return;
  }
  s_imu_test_last_ms = now;
  rc = bsp_imu_read_motion(&sample);
  if (rc == BSP_EBUSY) {
    printf("LSM6DSO: waiting for accel/gyro data\r\n");
    return;
  }
  if (rc != BSP_OK) {
    printf("LSM6DSO read failed: rc=%d\r\n", rc);
    return;
  }
  for (uint8_t axis = 0; axis < 3u; axis++) {
    accel_mg[axis] = (int32_t)(sample.accel_mps2[axis] * (1000.0f / 9.80665f));
    gyro_mdps[axis] = (int32_t)(sample.gyro_dps[axis] * 1000.0f);
  }
  printf("%lu ms accel[mg]=%ld,%ld,%ld gyro[mdps]=%ld,%ld,%ld\r\n",
         (unsigned long)sample.timestamp_ms,
         (long)accel_mg[0], (long)accel_mg[1], (long)accel_mg[2],
         (long)gyro_mdps[0], (long)gyro_mdps[1], (long)gyro_mdps[2]);
}
#endif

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
  MX_FDCAN1_Init();
  MX_USART1_UART_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
#if APP_IMU_PRINT_TEST_ENABLE
  imu_print_test_init();
#else
  app_main_init();    /* 板级 + 电机/伺服/力传初始化 */
#endif
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* 裸机主循环：每调用一次推进一拍，内部自己控 10 ms 节拍并让出 1 ms。
       四个 step（力采样 / 状态机 / CAN / IMU）都在这里面顺序执行。 */
#if APP_IMU_PRINT_TEST_ENABLE
    imu_print_test_step();
#else
    app_main_loop();
#endif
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1;
  RCC_OscInitStruct.PLL.PLLN = 36;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV6;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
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
