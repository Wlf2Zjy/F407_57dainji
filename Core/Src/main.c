/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#define DIR_GPIO_Port GPIOA
#define DIR_Pin GPIO_PIN_9

// 电机参数
typedef struct {
    uint8_t current_subdivision;  // 当前细分
    uint16_t target_rpm;          // 目标转速 (60 RPM)
} Motor_TypeDef;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
Motor_TypeDef motor = {8, 60};  // 默认8细分，60RPM
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void SubdivisionSet(uint8_t i);												//细分设置
void TMC2209_SetDirection(uint8_t dir);
void UpdatePWMFrequency(uint8_t subdivision);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */


/**
 * @brief 设置电机旋转方向
 * @param dir 0 = 顺时针, 1 = 逆时针
 */
void TMC2209_SetDirection(uint8_t dir)
{
    if(dir == 0)
    {
        HAL_GPIO_WritePin(DIR_GPIO_Port, DIR_Pin, GPIO_PIN_RESET); // 顺时针
    }
    else
    {
        HAL_GPIO_WritePin(DIR_GPIO_Port, DIR_Pin, GPIO_PIN_SET);   // 逆时针
    }
}

void UpdatePWMFrequency(uint8_t subdivision)
{
    uint32_t steps_per_rev;
    uint32_t required_freq;
    uint32_t arr_value;
    
    // 根据细分计算每转所需脉冲数
    switch(subdivision)
    {
        case 8:
            steps_per_rev = 1600;  // 200 * 8
            break;
        case 16:
            steps_per_rev = 3200;  // 200 * 16
            break;
        case 32:
            steps_per_rev = 6400;  // 200 * 32
            break;
        case 64:
            steps_per_rev = 12800; // 200 * 64
            break;
        default:
            steps_per_rev = 1600;  // 默认8细分
            break;
    }
    
    // 计算所需频率：频率 = (RPM × 每转脉冲数) ÷ 60
    required_freq = (motor.target_rpm * steps_per_rev) / 60;
    
    // 计算ARR值：ARR = (定时器时钟 ÷ 频率) - 1
    // 定时器时钟 = 168MHz / (PSC + 1) = 168MHz / 168 = 1MHz
    arr_value = (1000000 / required_freq) - 1;
    
    // 停止PWM输出
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
    
    // 更新ARR值
    __HAL_TIM_SET_AUTORELOAD(&htim1, arr_value);
    
    // 重新启动PWM输出
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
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
  MX_TIM1_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */


  SubdivisionSet(16);  //在此处设置8，16，32，64细分
  UpdatePWMFrequency(16);
  /* 使能驱动器 (EN=0 有效) */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_RESET);

  /* 启动 TIM1 CH1 PWM 输出 (PA8 → STEP) */
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		//HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_9); // 切换方向
    // 顺时针转 5 秒
    TMC2209_SetDirection(0);
    HAL_Delay(5000);

    // 逆时针转 5 秒
    TMC2209_SetDirection(1);
    HAL_Delay(5000);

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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void SubdivisionSet(uint8_t i)
{
    if(i == 8)
    {
        HAL_GPIO_WritePin(GPIOA, MS2_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOA, MS1_Pin, GPIO_PIN_RESET);
    }
    else if(i == 32)
    {
        HAL_GPIO_WritePin(GPIOA, MS2_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOA, MS1_Pin, GPIO_PIN_SET);
    }
    else if(i == 64)
    {
        HAL_GPIO_WritePin(GPIOA, MS2_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOA, MS1_Pin, GPIO_PIN_RESET);
    }
    else
    {
        HAL_GPIO_WritePin(GPIOA, MS2_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOA, MS1_Pin, GPIO_PIN_SET);  //16细分
    }
}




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
