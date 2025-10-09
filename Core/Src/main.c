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

// TMC2209 UART 寄存器地址定义 (R/W 地址 = 实际地址 | 0x80)
#define TMC_WRITE_GCONF         0x80  // GCONF: Global configuration flags (0x00 | 0x80)
#define TMC_WRITE_TCOOLTHRS     0x90  // TCOOLTHRS: CoolStep and StallGuard threshold (0x10 | 0x80)
#define TMC_WRITE_SGTHRS        0xC0  // SGTHRS: StallGuard threshold (0x40 | 0x80)

// GCONF 寄存器位定义
// 配置 DIAG 引脚为 StallGuard4 输出 (Bit 9 = 1) 且为 Push/Pull (Bit 8 = 1)
#define GCONF_DIAG_STALL_PUSH_PULL (1 << 9) | (1 << 8)

// TMC2209 默认从地址 (MS1/MS2 = GND/GND 时为 0)
#define TMC2209_SLAVE_ADDRESS   0x00

// DIAG 引脚定义 (PC9)
#define TMC_DIAG_PIN_STALL_PROTECTION_Pin GPIO_PIN_9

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
Motor_TypeDef motor = {8, 100};  // 默认8细分，60RPM
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void SubdivisionSet(uint8_t i);                                        //细分设置
void TMC2209_SetDirection(uint8_t dir);
void UpdatePWMFrequency(uint8_t subdivision);
uint8_t TMC2209_CRC8(uint8_t *datagram, uint8_t len);                  // 计算CRC
void TMC2209_WriteRegister(uint8_t address, uint32_t value);           // 写入寄存器
void TMC2209_Init_StallGuard(uint8_t stall_threshold);                 // StallGuard初始化配置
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

/**
 * @brief 计算 TMC2209 UART 协议的 CRC8 校验值 (多项式 x^8 + x^2 + x^1 + x^0)
 * @param datagram 待校验数据包 (Sync + MasterAddr + SlaveAddr + RegAddr + Data)
 * @param len 数据包长度 (通常为 6 字节，不含 CRC)
 * @retval 8位 CRC 校验值
 */
uint8_t TMC2209_CRC8(uint8_t *datagram, uint8_t len) {
    uint8_t crc = 0;
    uint8_t *data = datagram;
    uint8_t i, j;

    for (i = 0; i < len; i++) {
        crc ^= data[i];
        for (j = 0; j < 8; j++) {
            if (crc & 0x80) {
                crc = (crc << 1) ^ 0x07; // 0x07 是多项式 x^8 + x^2 + x^1 + x^0 的截断值
            } else {
                crc = (crc << 1);
            }
        }
    }
    return crc;
}

/**
 * @brief 向 TMC2209 写入寄存器
 * @param address 寄存器的写入地址 (已包含 0x80)
 * @param value 32位数据值
 */
void TMC2209_WriteRegister(uint8_t address, uint32_t value) {
    // 写入数据包: Sync(0x05) + Master_Addr(0x00) + Write_Reg_Addr + Data(4bytes) + CRC
    uint8_t datagram[7];

    // 1. 同步字节
    datagram[0] = 0x05;
    // 2. 主机地址 (通常为 0x00)
    datagram[1] = 0x00;
    // 3. 写入寄存器地址 (已包含 0x80)
    datagram[2] = address;
    // 4. 32位数据，高位在前 (Big Endian)
    datagram[3] = (uint8_t)(value >> 24);
    datagram[4] = (uint8_t)(value >> 16);
    datagram[5] = (uint8_t)(value >> 8);
    datagram[6] = (uint8_t)(value >> 0);
    
    // 5. 计算 CRC：对前 7 个字节计算 CRC
    uint8_t crc = TMC2209_CRC8(datagram, 7);

    // 6. 发送数据包 (7 bytes of data + 1 byte CRC)
    // 使用 huart2
    HAL_UART_Transmit(&huart2, datagram, 7, 100);
    HAL_UART_Transmit(&huart2, &crc, 1, 100);

    // 7. 延迟，确保TMC2209处理完。单线UART通信中，发送结束后总线需要时间释放。
    HAL_Delay(1); 
}

/* TMC 寄存器地址 */
#define TMC_WRITE_IHOLD_IRUN    0x91  // 驱动电流 (0x11 | 0x80)
#define TMC_WRITE_TPWMTHRS      0x8A  // StealthChop 阈值 (0x0A | 0x80)
/**
 * @brief 初始化 TMC2209 寄存器以启用 StallGuard4 堵转保护
 * @param stall_threshold StallGuard 阈值 (0-255). 255最灵敏, 0最不灵敏。
 */
/**
 * @brief 完整的 TMC2209 StallGuard4 初始化配置
 * @param stall_threshold StallGuard 阈值 (0-255). 
 */
void TMC2209_Init_StallGuard(uint8_t stall_threshold)
{
    // --- 关键设置 1: 电流设置 (驱动器激活) ---
    // IHOLD_IRUN: IRUN=20 (约 62% 最大电流), IHOLD=10 (约 31%), IHOLDDELAY=8
    uint32_t ihold_irun_value = (8 << 16) | (20 << 8) | (10 << 0);
    TMC2209_WriteRegister(TMC_WRITE_IHOLD_IRUN, ihold_irun_value);


    // --- 关键设置 2: 模式和 DIAG 输出 ---
    // GCONF: 
    // Bit 2 (en_pwm_mode) = 1 (启用 StealthChop!)
    // Bit 8 (diag_pushpull) = 1
    // Bit 9 (diag_stall) = 1
    // Bit 0 (i_scale_analog)=0, Bit 1 (internal_Rsense)=1 (默认值 0x4)
    uint32_t gconf_value = (1 << 9) | (1 << 8) | (1 << 2) | 0x4; // 0x00000304 + 0x4 = 0x00000308 
    TMC2209_WriteRegister(TMC_WRITE_GCONF, gconf_value);


    // --- 关键设置 3: StealthChop 速度边界 ---
    // TPWMTHRS: 设置一个较高的值 (例如 500)，避免 StealthChop 意外退出。
    TMC2209_WriteRegister(TMC_WRITE_TPWMTHRS, 500); 

    // TCOOLTHRS (SG4 速度上限): 确保 SG4 激活。
    TMC2209_WriteRegister(TMC_WRITE_TCOOLTHRS, 0x00010000); 

    // --- 关键设置 4: 灵敏度 ---
    // SGTHRS: 设为最高灵敏度进行测试
    TMC2209_WriteRegister(TMC_WRITE_SGTHRS, (uint32_t)stall_threshold); 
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


  SubdivisionSet(8);  //在此处设置8，16，32，64细分
  UpdatePWMFrequency(8);
  /* 使能驱动器 (EN=0 有效) */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_RESET);
	
	/* 配置TMC2209 StallGuard4. 灵敏度设为 10 (需根据电机和负载调试) */
  TMC2209_Init_StallGuard(200);

  /* 启动 TIM1 CH1 PWM 输出 (PA8 → STEP) */
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
	
  // StallGuard 触发时，DIAG 引脚会从高电平变为低电平。
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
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
    HAL_Delay(50000);

    // 逆时针转 5 秒
//    TMC2209_SetDirection(1);
//    HAL_Delay(5000);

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

// 发生 StallGuard 触发时，DIAG 引脚会拉低。
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
// PC9 触发中断
    if (GPIO_Pin == TMC_DIAG_PIN_STALL_PROTECTION_Pin) 
    {
        // StallGuard 触发时，DIAG 引脚会拉低（下降沿触发）
        
        // 1. 停止电机（最快速的保护措施）
        HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
        
        // 2. 禁用驱动
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_SET); // EN=1 禁用驱动

        // 3. 报告堵转信息（例如通过串口打印）
        // printf("MOTOR STALL DETECTED! Stopping motor.\r\n");

        // 4. 可以添加等待和重新启动的逻辑，或者进入错误处理
        // ...
        
        // 注意：StallGuard 标志位在 GSTAT 寄存器中，可以通过 UART 读取来清除或确认
        // GSTAT (0x01) 寄存器的 bit 1 (sg_stop) 标志堵转。读取并写入 '1' 到该位可清除标志。
        
        // 恢复驱动 (示例)
        // HAL_Delay(500);
        // HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_RESET);
        // HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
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
