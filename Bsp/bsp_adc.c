#include "bsp_adc.h"
#include "adc.h"
#include <stdio.h>
#include "bsp_foc.h"

static volatile uint16_t s_ia, s_ib, s_vbus;     /* 最近一拍的原始码：IA、IB、VBUS（中断写、主循环读） */
static volatile uint32_t s_cnt;                  /* 转换完成计数。不涨 = ADC 冻结（PWM 停了），此时 ia/ib 是旧快照 */
static uint16_t s_zero_a, s_zero_b, s_zero_c;    /* 零点码值：ia/ib 减掉它才是真实电流；VBUS 的零点只打印、不参与计算 */

static float s_zero_a_f, s_zero_b_f;             /* 零点的浮点跟踪值，空闲时慢慢更新；s_zero_a/b 是它取整后的结果 */

/* 启动 ADC 注入组（中断方式）。之后每个 PWM 周期由 TIM1_CC4 触发一次，
 * 三个 rank 转完进回调。跟踪值先给 2048（半量程），免得"先 enable 后标定"时从 0 开始追 */
void bsp_adc_init(void)
{
		s_zero_a_f = 2048.0f;
		s_zero_b_f = 2048.0f;
		if (HAL_ADCEx_InjectedStart_IT(&hadc1) != HAL_OK)
    {
        Error_Handler();
    }
}

/* ADC 注入完成回调（20 kHz）：存三路结果 → 空闲时跟踪零点 → 跑 FOC 控制环。
 * 三个注入通道都转完才进这里。整个 20 kHz 控制环就是从这个函数进去的 */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance != ADC1) return;              /* 只处理 ADC1，别的 ADC 不归这管 */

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

/* ---- 只读 getter：原始码值，换算成安培在 bsp_foc.c / main.c 里做 ---- */
uint16_t bsp_adc_ia(void)     { return s_ia; }
uint16_t bsp_adc_ib(void)     { return s_ib; }
uint16_t bsp_adc_vbus(void)   { return s_vbus; }
uint32_t bsp_adc_count(void)  { return s_cnt; }

/* 重新标定零点：阻塞约 1 s，每隔 1 ms 取一个最新样本，共 1000 个求平均。
 * 调用前要先关 FOC 输出，让绕组里真的没电流；标定工况和运行工况不一样时，
 * 剩下的偏差交给回调里的运行时跟踪慢慢修 */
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

/* 零点码值 getter（标定值 + 运行时跟踪后的结果） */
uint16_t bsp_adc_zero_a(void) { return s_zero_a; }
uint16_t bsp_adc_zero_b(void) { return s_zero_b; }
