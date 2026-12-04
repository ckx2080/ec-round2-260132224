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
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "arm_home.h"
#include "arm_imu.h"
#include "arm_motion.h"
#include "arm_state.h"
#include "protocol.h"
#include "bsp_pwm.h"
#include "bsp_pwm_measure.h"
#include "bsp_time.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* T4：1Hz 行里与实测倾角对比的关节（传感器装在哪根连杆就选哪根） */
#define IMU_CMP_JOINT   PWM_J_SHOULDER




/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static uint32_t  s_tick5;       /* 5ms 节拍计数（用于验证时基） */
static uint32_t  s_last_sec;    /* 上次打印的秒数 */
static ArmMotion g_motion;      /* 回零与日常运动共用同一个轨迹对象 */
static uint8_t   s_imu_ok;      /* IMU 初始化结果，开机前 5 秒重复打印 */
static uint8_t   s_boot_cnt;
static uint16_t  s_led_cnt;     /* LED 闪烁分频（500ms） */
static uint8_t   s_key_prev;    /* 按键上次电平，用于下降沿 */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* 复位原因解码：开机自检行用（T0） */
static const char *Boot_ResetReason(uint32_t csr)
{
    if ((csr & RCC_CSR_PORRSTF)  != 0U) { return "POR"; }
    if ((csr & RCC_CSR_PINRSTF)  != 0U) { return "PIN"; }
    if ((csr & RCC_CSR_SFTRSTF)  != 0U) { return "SW"; }
    if ((csr & RCC_CSR_IWDGRSTF) != 0U) { return "IWDG"; }
    if ((csr & RCC_CSR_WWDGRSTF) != 0U) { return "WWDG"; }
    if ((csr & RCC_CSR_LPWRRSTF) != 0U) { return "LPWR"; }
    return "UNKNOWN";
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
  MX_I2C1_Init();
  MX_TIM2_Init();
  MX_USART1_UART_Init();
  MX_USB_DEVICE_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */
    /* T0 自检行：工程名 / 系统时钟 / 复位原因 */
    printf("[boot] %s clk=%luHz rst=%s\r\n",
           "ec-round2-260132224",
           (unsigned long)SystemCoreClock,
           Boot_ResetReason(RCC->CSR));
    RCC->CSR |= RCC_CSR_RMVF;          /* 清复位标志 */

    BSP_Time_Init();
    ArmState_Init();
    Protocol_Init(&g_motion);   /* 协议层绑定轨迹对象 */
    BSP_Pwm_Init();

    /* 姿态传感器：初始化 + 静止零偏校准（约 0.7s，期间机械臂须静止） */
    s_imu_ok = ArmImu_Init();
    printf("[imu] init %s err=%u\r\n", (s_imu_ok != 0U) ? "ok" : "FAIL",
           (unsigned)ArmImu_GetError());

#if PWM_MEASURE_ENABLE
    BSP_PwmMeasure_Init();      /* 需要 PA0 与 PA6 短接 */
#endif

    /* 外接状态灯：PA4 -> 330R -> LED -> GND（板载 RGB 在 PA1~PA3，被舵机占用） */
    {
        GPIO_InitTypeDef io = {0};
        io.Mode  = GPIO_MODE_OUTPUT_PP;
        io.Pull  = GPIO_NOPULL;
        io.Speed = GPIO_SPEED_FREQ_LOW;
        io.Pin   = GPIO_PIN_4;
        HAL_GPIO_Init(GPIOA, &io);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
    }

    ArmHome_Start(&g_motion, ARM_HOME_DURATION_MS);   /* 上电自动回零 */
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (BSP_Time_Take5ms()) {
        s_tick5++;              /* 每 5ms 加一，1 秒应到 200 */

        /* T0：LED 1Hz 闪烁（500ms 翻转），PC13 与外接 PA4 同步 */
        if (++s_led_cnt >= 100U) {
            s_led_cnt = 0U;
            HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
            HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_4);
        }

        /* 所有运动（回零 / 上位机目标 / 按键）都靠这一拍推进 */
        (void)ArmMotion_Step(&g_motion, 5U);

        if (ArmHome_Poll(&g_motion) != 0U) {
            /* 回零刚结束、机械臂静止：重新取倾角基准，避免用运动中的姿态做种子 */
            ArmImu_ResetPitch();
        }

        ArmImu_Poll();                   /* 内部 20Hz 采样 + 故障判定 */
        Protocol_ReportPoll();           /* 20Hz 上报 0x10 */

        if (g_fault) {                   /* 故障态：立刻停在当前位置 */
            ArmMotion_Abort(&g_motion);
        }
    }

    /* T0：按键翻转 LED（PB0 上拉，按下为低，下降沿触发） */
    {
        uint8_t key = (HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == GPIO_PIN_RESET) ? 1U : 0U;
        if ((key != 0U) && (s_key_prev == 0U)) {
            HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
            HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_4);
        }
        s_key_prev = key;
    }

    Protocol_Poll();                 /* 解析收到的字节 */

    if ((BSP_Time_Ms() - s_last_sec) >= 1000U) {   /* 1Hz 自检打印 */
        s_last_sec = BSP_Time_Ms();

        /* 不用 %f：newlib-nano 默认不支持浮点格式化，省 Flash */
        int tgt10 = (int)(BSP_Pwm_GetAngleDeg(IMU_CMP_JOINT) * 10.0f);
        int imu10 = (int)(ArmImu_GetPitch() * 10.0f);
        int err10 = imu10 - tgt10;

        printf("ms=%lu tick5=%lu st=0x%02X lim=%u tgt=%d.%d imu=%d.%d err=%d.%d\r\n",
               (unsigned long)s_last_sec, (unsigned long)s_tick5,
               (unsigned)ArmState_Pack(), (unsigned)g_limit,
               tgt10 / 10, (tgt10 < 0 ? -tgt10 : tgt10) % 10,
               imu10 / 10, (imu10 < 0 ? -imu10 : imu10) % 10,
               err10 / 10, (err10 < 0 ? -err10 : err10) % 10);
        s_tick5 = 0U;

        /* 开机前 5 秒重复打印初始化结果：串口助手往往开得晚，一次容易错过 */
        if (s_boot_cnt < 5U) {
            s_boot_cnt++;
            printf("[boot] imu=%s homing=%u\r\n",
                   (s_imu_ok != 0U) ? "ok" : "FAIL",
                   (unsigned)g_homing);
        }
    }

#if PWM_MEASURE_ENABLE
    BSP_PwmMeasure_Poll();      /* 1Hz 打印一次实测脉宽 */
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL_DIV1_5;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

int _write(int fd, char *ptr, int len)
{
    (void)fd;
    HAL_UART_Transmit(&huart1, (uint8_t *)ptr, (uint16_t)len, HAL_MAX_DELAY);
    return len;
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
