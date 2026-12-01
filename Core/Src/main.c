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
#include "adc.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <math.h>
#include "foc_config.h"
#include "foc_math.h"
#include "bsp_time.h"
#include "bsp_uart.h"
#include "bsp_pwm.h"
#include "bsp_adc.h"
#include "bsp_hall.h"
#include "bsp_bldc.h"
#include <string.h>
#include <stdlib.h>
#include "bsp_foc.h"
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
static uint32_t s_t_th   = 0;        /* trace 节拍 */
static float    s_vq_cmd = 0.0f;     /* 给人看的 Vq 副本 */
static uint8_t  s_trace  = 0;        /* 1 = 5 Hz 打印 θ,ia,ib */


/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void shell(void);
static void foc_start(void);
static void foc_status(void);
static void foc_math_selftest(void);
static void foc_svpwm_selftest(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_DMA_Init();
  MX_USART3_UART_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
/* ① 先让驱动板上电，后面的模拟量都依赖它 */
HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_SET);
HAL_Delay(10);              /* 5 → 10 ms，给内部 LDO 和 CSA 更充裕的时间 */

/* ② 时基（后面测速、超时都要用） */
bsp_time_init();

/* ③ 串口（后面所有 printf 依赖它） */
bsp_uart_init();

bsp_hall_init();        /* 读初始霍尔 + 给 s_edge_us 赋当前时刻 */

/* ④ PWM：配 CC4E、清 BKE、开定时器 */
bsp_pwm_init();
bsp_pwm_start();
bsp_pwm_set_duty(500, 500, 500);

/* ⑤ ADC：启动注入组，等 CC4 触发 */
bsp_adc_init();

/* ⑥ 等 PWM 和 CSA 都稳下来，再标零点 */
HAL_Delay(100);                                        
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    shell();

    if (s_trace)
    {
        uint32_t now = bsp_time_now_us();
        if (now - s_t_th >= 5000U)      /* 200 Hz，CSV：θ, ia, ib */
        {
            s_t_th = now;
            printf("%.1f,%.2f,%.2f\r\n",
                   bsp_hall_theta_deg(),
                   ((float)bsp_adc_ia() - (float)bsp_adc_zero_a()) * 0.00952f,
                   ((float)bsp_adc_ib() - (float)bsp_adc_zero_b()) * 0.00952f);
        }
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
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
int fputc(int ch, FILE *f)
{
    HAL_UART_Transmit(&huart3, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
    return ch;
}

/* Clarke/Park 自测：手算对照 + 往返误差 */
static void foc_math_selftest(void)
{
    float a, b, d, q, ia1, ib1, ic1;
    float max_err = 0.0f;

    printf("\r\n--- foc_math selftest ---\r\n");

    /* ① 手算对照：ia=1.0, ib=-0.5, ic=-0.5（三相平衡） */
    foc_clarke(1.0f, -0.5f, &a, &b);
    printf("clarke  : alpha=%.4f beta=%.4f  (expect 1.0000, 0.0000)\r\n", a, b);

    foc_park(a, b, 0.0f, &d, &q);
    printf("park  0 : d=%.4f q=%.4f  (expect 1.0000, 0.0000)\r\n", d, q);

    foc_park(a, b, FOC_PI * 0.5f, &d, &q);
    printf("park 90 : d=%.4f q=%.4f  (expect 0.0000, -1.0000)\r\n", d, q);

    /* ② 往返：clarke -> park -> inv_park -> inv_clarke，扫 0~350° */
    for (uint16_t i = 0; i < 36; i++)
    {
        float th  = (float)i * 10.0f * FOC_PI / 180.0f;
        float ia0 = 0.8f;
        float ib0 = -0.3f;

        foc_clarke(ia0, ib0, &a, &b);
        foc_park(a, b, th, &d, &q);
        foc_inv_park(d, q, th, &a, &b);
        foc_inv_clarke(a, b, &ia1, &ib1, &ic1);

        if (fabsf(ia1 - ia0) > max_err) max_err = fabsf(ia1 - ia0);
        if (fabsf(ib1 - ib0) > max_err) max_err = fabsf(ib1 - ib0);
    }

    printf("roundtrip max_err = %.6f  (expect < 0.001)\r\n", max_err);
    printf("--- selftest done ---\r\n\r\n");
}

/* SVPWM 扫角度自测：输出三相占空比 CSV */
static void foc_svpwm_selftest(void)
{
    const float vdc = 12.0f;
    const float mag = 0.9f * vdc / FOC_SQRT3;   /* 调制比 0.9 */

    printf("\r\n--- svpwm sweep ---\r\n");
    printf("idx,deg,da,db,dc\r\n");

    for (uint16_t i = 0; i < 72; i++)
    {
        float th = (float)i * 5.0f * FOC_PI / 180.0f;
        float da, db, dc;

        foc_svpwm(mag * cosf(th), mag * sinf(th), vdc, &da, &db, &dc);

        printf("%u,%u,%.4f,%.4f,%.4f\r\n",
               (unsigned)i, (unsigned)(i * 5), da, db, dc);
    }

    printf("--- svpwm done ---\r\n\r\n");
}

static void foc_start(void)
{
    bsp_foc_enable(0);
    bsp_pwm_start();              /* 恢复 MOE */

    bsp_bldc_step(1, 100);        /* V1 矢量 10%，把转子吸到已知位置 */
    HAL_Delay(500);

    bsp_bldc_foc_handover();      /* 六步交棒，CCR 回 50% */
    HAL_Delay(500);

    bsp_foc_init();
    s_vq_cmd = 0.0f;
    bsp_foc_set_vq(0.0f);
    bsp_foc_enable(1);            /* ← 先使能：PWM 进入运行状态 */
    printf("foc on, vq=0.000V\r\n");

    HAL_Delay(10000);              /* ← 等 5 秒，让 PWM / 地电位稳定 */
    printf("re-zero (running state)\r\n");
    bsp_adc_calibrate();          /* ← 再标定：此时标定与运行同工况 */
}

static void foc_status(void)
{
		float ia  = ((float)bsp_adc_ia()  - (float)bsp_adc_zero_a()) * 0.00952f;
		float ib  = ((float)bsp_adc_ib()  - (float)bsp_adc_zero_b()) * 0.00952f;
		float vdc =  (float)bsp_adc_vbus() * 0.02065f;


    printf("th=%6.1f ia=%6.2f ib=%6.2f vdc=%5.1f vq=%5.3f isr=%4.1f e=%lu bad=%lu jump=%lu c=%lu\r\n",
           bsp_hall_theta_deg(), ia, ib, vdc, s_vq_cmd, bsp_foc_isr_max_us(),
           (unsigned long)bsp_hall_edges(),
           (unsigned long)bsp_hall_err_bad(),
           (unsigned long)bsp_hall_err_jump(),
           (unsigned long)bsp_adc_count());
}

static void shell(void)
{
    char line[64];
    if (bsp_uart_get_line(line, sizeof line) <= 0) return;

    if (!strncmp(line, "vq ", 3))
    {
        s_vq_cmd = (float)atoi(line + 3) * 0.001f;   /* 串口给 mV */
        bsp_foc_set_vq(s_vq_cmd);
        printf("vq=%.3fV\r\n", s_vq_cmd);
    }
    else if (!strcmp(line, "start"))  foc_start();
    else if (!strcmp(line, "stop"))
    {
    bsp_foc_enable(0);
    bsp_pwm_stop();        /* 清 MOE，六路全灭；ADC 随之停采 */
    printf("stop (MOE=0, adc frozen)\r\n");
    }
    else if (!strcmp(line, "zero"))
    {
        bsp_foc_enable(0);
        HAL_Delay(200);
        bsp_adc_calibrate();
    }
    else if (!strcmp(line, "status"))   foc_status();
    else if (!strcmp(line, "trace on"))  { s_trace = 1; printf("trace on\r\n");  }
    else if (!strcmp(line, "trace off")) { s_trace = 0; printf("trace off\r\n"); }
		else if (!strncmp(line, "ofs ", 4)) { bsp_foc_set_ofs((float)atoi(line+4)); printf("ofs=%d\r\n", atoi(line+4)); }
		else if (!strcmp(line, "duty0"))
{
    bsp_pwm_set_duty(0, 0, 0);
    printf("duty=0, phases shorted\r\n");
}
    else printf("? %s\r\n", line);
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
