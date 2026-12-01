#include "bsp_adc.h"
#include "adc.h"
#include <stdio.h>
#include "bsp_foc.h"

static volatile uint16_t s_ia, s_ib, s_vbus;
static volatile uint32_t s_cnt;
static uint16_t s_zero_a, s_zero_b, s_zero_c;    /* ← 三个零点 */

static float s_zero_a_f, s_zero_b_f;

void bsp_adc_init(void)
{
		s_zero_a_f = 2048.0f;
		s_zero_b_f = 2048.0f;
		if (HAL_ADCEx_InjectedStart_IT(&hadc1) != HAL_OK)
    {
        Error_Handler();
    }
}

/* 三个注入通道都转完才进这里 */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance != ADC1) return;

    /* JDR1/2/3 直接存着三个 rank 的结果，读一次就清标志 */
		s_ia   = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
		s_ib   = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_2);
		s_vbus = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_3);
    s_cnt++;
	
		if (bsp_foc_idle())
		{   /* 20kHz × 0.00005 → 时间常数约 1 s，慢慢追 */
    s_zero_a_f += ((float)s_ia - s_zero_a_f) * 0.00005f;
    s_zero_b_f += ((float)s_ib - s_zero_b_f) * 0.00005f;
    s_zero_a = (uint16_t)s_zero_a_f;
    s_zero_b = (uint16_t)s_zero_b_f;
		}
	
	
		bsp_foc_run();      /* 20 kHz 控制环，函数内部自己判断使能 */
}

uint16_t bsp_adc_ia(void)     { return s_ia; }
uint16_t bsp_adc_ib(void)     { return s_ib; }
uint16_t bsp_adc_vbus(void)   { return s_vbus; }
uint32_t bsp_adc_count(void)  { return s_cnt; }

/* 上电静止时调用：采样 1000 次求平均，作为零点偏移 */
void bsp_adc_calibrate(void)
{
    uint32_t sum_a = 0, sum_b = 0, sum_c = 0;
    const uint16_t N = 1000;

    for (uint16_t i = 0; i < N; i++)
    {
        sum_a += s_ia;
        sum_b += s_ib;
        sum_c += s_vbus;
        HAL_Delay(1);              /* 20 kHz 下 1 ms 内有 20 个新样本，取最近一个 */
    }

    s_zero_a = (uint16_t)(sum_a / N);
    s_zero_b = (uint16_t)(sum_b / N);
    s_zero_c = (uint16_t)(sum_c / N);

		s_zero_a_f = (float)s_zero_a;
		s_zero_b_f = (float)s_zero_b;
    printf("zero: A=%u B=%u VB=%u\r\n", s_zero_a, s_zero_b, s_zero_c);
}

uint16_t bsp_adc_zero_a(void) { return s_zero_a; }
uint16_t bsp_adc_zero_b(void) { return s_zero_b; }
uint16_t bsp_adc_zero_c(void) { return s_zero_c; }
