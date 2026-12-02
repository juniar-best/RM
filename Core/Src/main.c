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
#include "can.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "drv_can.h"
#include "motor_pid.h"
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

/* ===================== 电机反馈 + 速度环 PID ===================== */

/* ---- Data Feedback ---- */
volatile int16_t  Motor1_Speed_RPM    = 0;   /* 转子转速，单位 rpm，符号表示转向 */
volatile int16_t  Motor1_Current      = 0;   /* 实际转矩电流，-16384 ~ 16384 */
volatile uint32_t Motor1_Last_Rx_Tick = 0;   /* 最后一次收到反馈的时刻 */
volatile uint8_t  Motor1_Online       = 0;   /* 是否已收到过反馈帧 */

volatile float Target_RPM = 2000.0f;

/* ---- PID控制器 ---- */
PID_TypeDef Speed_PID;

/**
 * @brief CAN 接收回调：解析 C620 的 0x201 反馈帧
 *
 * @param Rx_Buffer CAN接收信息的结构体
 */
void Motor_Call_Back(struct Struct_CAN_Rx_Buffer *Rx_Buffer)
{
    /* 回传标识符 = 0x200 + 电调 ID，ID = 1 时就是 0x201 */
    if (Rx_Buffer->Header.StdId == 0x201)
    {
        /* DATA[2..3]：转子转速，高字节在前 */
        Motor1_Speed_RPM = (int16_t)((Rx_Buffer->Data[2] << 8) | Rx_Buffer->Data[3]);
        /* DATA[4..5]：实际转矩电流 */
        Motor1_Current   = (int16_t)((Rx_Buffer->Data[4] << 8) | Rx_Buffer->Data[5]);

        Motor1_Last_Rx_Tick = HAL_GetTick();
        Motor1_Online       = 1;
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
  MX_CAN1_Init();
  /* USER CODE BEGIN 2 */
  CAN_Filter_Mask_Config(&hcan1, CAN_FILTER(0) | CAN_FIFO_0 | CAN_STDID | CAN_DATA_TYPE, 0, 0);
  CAN_Init(&hcan1, Motor_Call_Back);

  /* 速度环参数：输出即电流指令，范围 ±16384 对应 ±20 A */
  PID_Init(&Speed_PID,
           6.0f,       /* Kp */
           0.15f,      /* Ki */
           0.0f,       /* Kd：转速信号噪声大，先不加微分 */
           8000.0f,    /* 积分累加上限 */
           8000.0f);   /* 输出上限，8000 / 16384 × 20 A ≈ 9.8 A */
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  uint32_t Last_Ctrl_Tick = 0;

  while (1)
  {
    uint32_t now = HAL_GetTick();

    /* 10 ms 固定控制周期，即 100 Hz */
    if (now - Last_Ctrl_Tick >= 10)
    {
      Last_Ctrl_Tick = now;

      int16_t cmd;

      if ((Motor1_Online == 0) || (now - Motor1_Last_Rx_Tick > 200))
      {
        /* 200 ms 没收到反馈：电调未上电、接线断开或 ID 不匹配，
           清空 PID 状态并切断输出，避免积分继续累积 */
        PID_Reset(&Speed_PID);
        Motor1_Online = 0;
        cmd = 0;
      }
      else
      {
        /* 速度环：目标转速与实测转速的偏差 → 电流指令 */
        cmd = (int16_t)PID_Location_Calc(&Speed_PID, Target_RPM, (float)Motor1_Speed_RPM);
      }

      CAN1_0x200_Tx_Data[0] = (uint8_t)(cmd >> 8);
      CAN1_0x200_Tx_Data[1] = (uint8_t)(cmd);

      CAN_Send_Data(&hcan1, 0x200, CAN1_0x200_Tx_Data, 8);
    }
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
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
