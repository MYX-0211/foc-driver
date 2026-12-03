#include "bsp_pwm.h"
#include "tim.h"
#include "foc_config.h"
#include "gpio.h"
#include <stdio.h>   

/* 上电初始化：只配 CH4，不启动计数、不输出（输出由 bsp_pwm_start 开） */
void bsp_pwm_init(void)
{
    /* CH4 改成无引脚输出后，HAL 不会自动置 CC4E，手动打开供 ADC 触发 */
    TIM1->CCER |= TIM_CCER_CC4E;

    /* 打开 CH4 比较中断，用来在 PB1 上打标记 */
    __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_CC4);
}

/* 打开六路：主输出 + 互补输出 + MOE。start 命令里也会再调一次，用来从 BKIN 封锁中恢复 */
void bsp_pwm_start(void)
{
    /* 三个通道各启一次：HAL 打开主输出 CCxE 并置 MOE（不碰互补输出） */
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);

    /* F4 的 HAL 只管主输出，互补输出要单独打开 */
    TIM1->CCER |= (TIM_CCER_CC1NE | TIM_CCER_CC2NE | TIM_CCER_CC3NE);
}

/* 立刻封锁六路：直接清 MOE（比 HAL 快）。实测（12-03）ADC 随之冻结：stop 后连发 status，c 不再涨，ia/ib/vqo 是最后一拍快照。
 * 原因：ADC 注入触发取自 CC4 的输出级信号，输出级受 MOE 门控（CC4E 必须置 1 才有触发，是同一个门）。恢复采样靠 bsp_pwm_start() 重置 MOE */
void bsp_pwm_stop(void)
{
    TIM1->BDTR &= ~TIM_BDTR_MOE;      /* 直接清 MOE，比 HAL 快 */
}

/* 写三相占空比（千分比：500 = 50%）。只改 CCR，不碰使能位。
 * 中心对齐 PWM1 模式下 CNT < CCR 时上桥导通，所以 CCR 越大占空比越高 */
void bsp_pwm_set_duty(uint16_t a, uint16_t b, uint16_t c)
{
    /* 钳到安全上限 70%：三通道注入采样共 5.7 µs，占空比再高第三路就采到开关沿 */
    if (a > FOC_DUTY_LIMIT) a = FOC_DUTY_LIMIT;
    if (b > FOC_DUTY_LIMIT) b = FOC_DUTY_LIMIT;
    if (c > FOC_DUTY_LIMIT) c = FOC_DUTY_LIMIT;

    /* 千分比 → CCR，除的是刻度不是上限 */
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)a * FOC_PWM_ARR / FOC_DUTY_SCALE);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, (uint32_t)b * FOC_PWM_ARR / FOC_DUTY_SCALE);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, (uint32_t)c * FOC_PWM_ARR / FOC_DUTY_SCALE);
}

/* TIM1 比较匹配中断的 HAL 回调。CH4 配的是中心对齐模式 1（CMS=01），这种模式下
 * 比较中断标志每周期只置一次 → 每周期只进来一次，PB1 翻出 10 kHz 方波给 LA 当时间标记 */
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_4)     /* 只认 CH4，CH1~3 没开中断 */
    {
        HAL_GPIO_TogglePin(DBG_MARK_GPIO_Port, DBG_MARK_Pin);
    }
}
