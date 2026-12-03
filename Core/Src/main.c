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
#include "foc_config.h"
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
static float    s_iq_cmd = 0.0f;     /* 给人看的 iq 副本 */
static uint8_t  s_trace  = 0;        /* 1 = 200 Hz 打印 θ,ia,ib（CSV，给 trace 命令用） */


/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void shell(void);
static void foc_start(void);
static void foc_status(void);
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

/* ④ PWM：配 CC4E、开定时器并输出六路（BKIN 由 CubeMX 配好：nFAULT 拉低自动封锁） */
bsp_pwm_init();
bsp_pwm_start();
bsp_pwm_set_duty(500, 500, 500);

/* ⑤ ADC：启动注入组，等 CC4 触发 */
bsp_adc_init();

/* ⑥ 等 PWM 和 CSA 稳定。零点不在上电标了：改到 start 里、在运行工况下标 */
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
                   ((float)bsp_adc_ia() - (float)bsp_adc_zero_a()) * FOC_I_LSB_A,
                   ((float)bsp_adc_ib() - (float)bsp_adc_zero_b()) * FOC_I_LSB_A);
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
  /* HSE 8 MHz → PLL M=8 / N=336 / P=2 → SYSCLK 168 MHz（Flash 5 等待周期）
   * APB1 = 42 MHz（TIM2 挂 APB1，定时器时钟 ×2 = 84 MHz → 1 µs 刻度）
   * APB2 = 84 MHz（TIM1 挂 APB2，定时器时钟 ×2 = 168 MHz → ARR 4200 = 20 kHz） */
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
/* printf 重定向：MicroLIB 调 fputc 发每个字符 → USART3 逐字节阻塞发送（460800 下 1 字符 ≈ 22 µs） */
int fputc(int ch, FILE *f)
{
    HAL_UART_Transmit(&huart3, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
    return ch;
}

/* start 命令：FOC 起动流程。
 * ① 六步 V1 矢量 10% 吸 500 ms，把转子拉到已知位置 → 交棒（六路使能、CCR 回 50%）
 * ② 清状态、开环 Vq=0 使能（此时电机不出力，零点跟踪器开始工作）
 * ③ 等 10 s 让 PWM/CSA 偏置稳定 → 在运行工况下重标零点。之后用 vq / iq 命令给给定 */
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
    bsp_foc_enable(1);            /* ← 先使能（Vq=0 → 零矢量不出力），零点跟踪器从此开始工作 */
    bsp_foc_set_vq(0.0f);					/* 使能后再下给定，否则被守卫忽略 */
		printf("foc on, vq=0.000V\r\n");

    HAL_Delay(10000);              /* ← 等 10 s，让 PWM / CSA 偏置稳定 */
    printf("re-zero (running state)\r\n");
    bsp_adc_calibrate();          /* ← 再标定：此时标定与运行同工况 */
}

/* status 命令：一行打印全部关键量（单位）。
 * th 电角度° | ia/ib 相电流 A | id/iq 旋转坐标系电流 A | vdc 母线 V | vqo 实际输出电压 V
 * isr 中断耗时峰值 µs | e/bad/jump 霍尔真边沿/非法态/跳格计数 | c ADC 转换计数（不涨=冻结）| trip 软件过流跳闸次数 */
static void foc_status(void)
{
    float ia  = ((float)bsp_adc_ia() - (float)bsp_adc_zero_a()) * FOC_I_LSB_A;   /* 原始码 → 安培 */
    float ib  = ((float)bsp_adc_ib() - (float)bsp_adc_zero_b()) * FOC_I_LSB_A;
    float vdc = (float)bsp_adc_vbus() * FOC_VBUS_LSB_V;

    printf("th=%6.1f ia=%6.2f ib=%6.2f id=%6.2f iq=%6.2f vdc=%5.1f vqo=%6.3f isr=%4.1f e=%lu bad=%lu jump=%lu c=%lu trip=%lu\r\n",
           bsp_hall_theta_deg(), ia, ib, bsp_foc_id(), bsp_foc_iq(), vdc,
           bsp_foc_vq_out(), bsp_foc_isr_max_us(),
           (unsigned long)bsp_hall_edges(),
           (unsigned long)bsp_hall_err_bad(),
           (unsigned long)bsp_hall_err_jump(),
           (unsigned long)bsp_adc_count(),
           (unsigned long)bsp_foc_trip());
}

/* ================= 阶跃捕获统计（step / avg 命令用） =================
 * 一次捕获 = 256 拍 = 12.8 ms。从这里算出 9 个判据，不用肉眼盯 CSV */
#define CAP_N 256                       /* 必须等于 bsp_foc.c 的 FOC_CAP_N */

typedef struct
{
    float vq0;      /* 阶跃前 3 拍 Vq 均值（V）：明显≠0 = 转子还在转（有反电势）或积分器有残留 */
    float iq0;      /* 阶跃前 3 拍 iq 均值（A）：应≈0 */
    float t10, t90; /* iq 到给定 10% / 90% 的时间（ms）；-1 = 12.8 ms 内没到（纯 P 就会这样） */
    float peak;     /* 窗口内 iq 最大值（A） */
    float over;     /* 超调 = (peak-ref)/ref × 100（%） */
    float mean;     /* 最后 64 拍（9.6~12.8 ms）iq 均值（A）≈ 稳态 */
    float p2p;      /* 最后 64 拍 Vq 峰峰值（V）= 抖动 / 振荡幅度，阶段 A 的主判据 */
    float vmax;     /* 窗口内 |Vq| 最大值（V）；≥1.95 = 顶到 FOC_VQ_MAX 削顶了 */
} cap_stat_t;

/* 等转子停稳：300 ms 内霍尔边沿数不再变就当停了；最多等 4.8 s。
 * 转子没停就阶跃，反电势会混进曲线，而且每次都不一样 */
static void cap_wait_still(void)
{
    uint32_t e0 = bsp_hall_edges();
    for (uint8_t i = 0; i < 16; i++)
    {
        HAL_Delay(300);
        uint32_t e1 = bsp_hall_edges();
        if (e1 == e0) return;                        /* 300 ms 没新边沿 = 停稳 */
        e0 = e1;
    }
}

/* 从捕获数组算 9 个判据，只填结构体不打印 */
static void cap_calc(cap_stat_t *st)
{
    float ref = s_iq_cmd;
    float s_iq0 = 0.0f, s_vq0 = 0.0f, s_mean = 0.0f;
    float vmin = 1e9f, vmax = -1e9f;                 /* 全窗口：看削顶 */
    float smin = 1e9f, smax = -1e9f, amax = -1e9f;   /* 后 64 拍：看抖动；amax 全窗口峰值 */
    st->t10 = -1.0f;  st->t90 = -1.0f;

    for (uint16_t i = 0; i < CAP_N; i++)
    {
        float iq = (float)bsp_foc_cap_iq(i) * 0.001f;
        float vq = (float)bsp_foc_cap_vq(i) * 0.001f;

        if (i < 3) { s_iq0 += iq; s_vq0 += vq; }                         /* 前 3 拍 = 阶跃前基线 */
        if (st->t10 < 0 && iq >= 0.1f * ref) st->t10 = (float)i * 0.05f;  /* 1 拍 = 50 µs */
        if (st->t90 < 0 && iq >= 0.9f * ref) st->t90 = (float)i * 0.05f;
        if (iq > amax) amax = iq;
        if (vq > vmax) vmax = vq;
        if (vq < vmin) vmin = vq;
        if (i >= CAP_N - 64)                                            /* 最后 64 拍 = 稳态段 */
        {
            s_mean += iq;
            if (vq > smax) smax = vq;
            if (vq < smin) smin = vq;
        }
    }
    st->vq0  = s_vq0 / 3.0f;
    st->iq0  = s_iq0 / 3.0f;
    st->peak = amax;
    st->over = (ref > 0.0f) ? (amax - ref) / ref * 100.0f : 0.0f;       /* 只算正阶跃 */
    st->mean = s_mean / 64.0f;
    st->p2p  = smax - smin;
    st->vmax = (vmax > -vmin) ? vmax : -vmin;
}

/* 一行判据。kp/ki/ref 一起打，复制进记录表不用再手写条件 */
static void cap_print(const char *tag, const cap_stat_t *st)
{
    char b10[8], b90[8];
    if (st->t10 < 0) strcpy(b10, "   --"); else sprintf(b10, "%5.1f", st->t10);
    if (st->t90 < 0) strcpy(b90, "   --"); else sprintf(b90, "%5.1f", st->t90);
    printf("%s kp=%.2f ki=%.0f ref=%.3f | vq0=%6.3f iq0=%6.3f t10=%s t90=%s peak=%6.3f over=%5.1f%% mean=%6.3f p2p=%6.3f vmax=%5.2f\r\n",
           tag, bsp_foc_kp(), bsp_foc_ki(), s_iq_cmd,
           st->vq0, st->iq0, b10, b90, st->peak, st->over, st->mean, st->p2p, st->vmax);
}

/* 原始数据 CSV：Excel 画图用 */
static void cap_dump(void)
{
    printf("t_ms,iq_f_mA,raw_mA,vq_mV\r\n");
    for (uint16_t i = 0; i < CAP_N; i++)
        printf("%u.%02u,%d,%d,%d\r\n", (unsigned)(i / 20), (unsigned)((i % 20) * 5),
               (int)bsp_foc_cap_iq(i), (int)bsp_foc_cap_raw(i), (int)bsp_foc_cap_vq(i));
    printf("--- step done ---\r\n");
}



/* 串口命令分发：每轮主循环取一行，按前缀匹配。
 * vq <mV> 开环电压 | iq <mA> 闭环 iq | start / stop | zero 重标零点 | status
 * trace on/off 200 Hz CSV | ofs <deg> 角度偏置 | duty0 三相下桥常通（诊断） */
static void shell(void)
{
    char line[64];
    if (bsp_uart_get_line(line, sizeof line) <= 0) return;    /* 没收到整行就直接返回 */

    if (!strncmp(line, "vq ", 3))
    {
        if (!bsp_foc_is_on()) { printf("not enabled: send start first\r\n"); return; }
				s_vq_cmd = (float)atoi(line + 3) * 0.001f;   /* 串口给 mV */
        bsp_foc_set_vq(s_vq_cmd);
        printf("vq=%.3fV\r\n", s_vq_cmd);
    }
    else if (!strcmp(line, "start"))  foc_start();
    else if (!strcmp(line, "stop"))
    {
    bsp_foc_enable(0);
    bsp_pwm_stop();        /* 清 MOE，六路全灭；ADC 随之冻结（12-03 实测），status 的 ia/ib/vqo 是最后一拍快照 */
    printf("stop (MOE=0, adc frozen)\r\n");
    }
    else if (!strcmp(line, "zero"))
    {
        bsp_foc_enable(0);                 /* 关输出 → 等 200 ms 电流归零 → 重标 */
        HAL_Delay(200);
        bsp_adc_calibrate();
    }
    else if (!strcmp(line, "status"))   foc_status();
    else if (!strcmp(line, "trace on"))  { s_trace = 1; printf("trace on\r\n");  }
    else if (!strcmp(line, "trace off")) { s_trace = 0; printf("trace off\r\n"); }
		else if (!strncmp(line, "ofs ", 4)) { bsp_foc_set_ofs((float)atoi(line+4)); printf("ofs=%d\r\n", atoi(line+4)); }
/* 诊断：三相下桥常通 = 短路电机、无开关；ADC 仍在采。用来分离"真实电流 vs 测量偏置" */
		else if (!strcmp(line, "duty0")){bsp_pwm_set_duty(0, 0, 0);printf("duty=0, phases shorted\r\n");}
    else if (!strncmp(line, "iq ", 3))
    {
        if (!bsp_foc_is_on()) { printf("not enabled: send start first\r\n"); return; }
				s_iq_cmd = (float)atoi(line + 3) * 0.001f;   /* 串口给 mA */
        bsp_foc_set_iq(s_iq_cmd);
        printf("iq=%.3fA (closed loop)\r\n", s_iq_cmd);
    }
    else if (!strncmp(line, "kp ", 3))
    {
        bsp_foc_set_kp((float)atoi(line + 3) * 0.01f);          /* 串口给 ×100：kp 150 = 1.50 V/A */
        printf("kp=%.2f V/A\r\n", bsp_foc_kp());
    }
    else if (!strncmp(line, "ki ", 3))
    {
        bsp_foc_set_ki((float)atoi(line + 3));                  /* 串口直接给 V/(A·s)：ki 100 */
        printf("ki=%.0f V/(A.s), integrator cleared\r\n", bsp_foc_ki());
    }
    else if (!strncmp(line, "step ", 5) || !strncmp(line, "avg ", 4))
    {
        if (!bsp_foc_is_on()) { printf("not enabled: send start first\r\n"); return; }
        uint8_t nrun = (line[0] == 'a') ? 5 : 1;                /* avg = 自动跑 5 次取平均 */
        s_iq_cmd = (float)atoi(strchr(line, ' ') + 1) * 0.001f;  /* 串口给 mA，只支持正阶跃 */
        cap_stat_t st, acc;
        uint8_t ndone = 0, n90 = 0;
        memset(&acc, 0, sizeof acc);

        printf("kp=%.2f ki=%.0f ref=%.3fA x%u\r\n", bsp_foc_kp(), bsp_foc_ki(), s_iq_cmd, (unsigned)nrun);
        for (uint8_t r = 0; r < nrun; r++)
        {
            bsp_foc_set_iq(0.0f);                 /* ① 先撤给定 */
            cap_wait_still();                     /* ② 等转子停稳 */
            bsp_foc_cap_start();                  /* ③ 先开捕获 */
            bsp_foc_set_iq(s_iq_cmd);             /* ④ 再下阶跃（第 0 拍记到的可能还是 0，正常） */
            uint32_t t0 = HAL_GetTick();          /* ⑤ 等 256 拍记满 ≈ 13 ms；50 ms 还没满 = 中断停了或跳闸了 */
            while (!bsp_foc_cap_done() && HAL_GetTick() - t0 < 50) { }
            if (!bsp_foc_cap_done()) { printf("capture timeout: isr stopped or tripped\r\n"); break; }

            cap_calc(&st);
            if (nrun == 1) cap_dump();            /* step 打原始 CSV；avg 只打统计行 */
            cap_print("run", &st);

            acc.vq0 += st.vq0;  acc.iq0 += st.iq0;  acc.peak += st.peak;  acc.over += st.over;
            acc.mean += st.mean; acc.p2p += st.p2p;  acc.vmax += st.vmax;
            if (st.t90 >= 0) { acc.t90 += st.t90; n90++; }   /* 到达时间只对"到了"的那些次平均 */
            ndone++;
        }
        bsp_foc_set_iq(0.0f);                     /* 测完撤给定，别让电机一直转 */

        if (nrun > 1 && ndone > 0)                /* avg 的汇总行 */
        {
            acc.vq0 /= ndone;  acc.iq0 /= ndone;  acc.peak /= ndone;  acc.over /= ndone;
            acc.mean /= ndone; acc.p2p /= ndone;  acc.vmax /= ndone;
            acc.t10 = -1.0f;
            acc.t90 = n90 ? acc.t90 / (float)n90 : -1.0f;
            cap_print("AVG", &acc);
        }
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
