#include "bsp_pwm.h"
#include "tim.h"
#include "foc_config.h"
#include "gpio.h"
#include <stdio.h>   

void bsp_pwm_init(void)
{
    /* CH4 改成无引脚输出后，HAL 不会自动置 CC4E，手动打开供 ADC 触发 */
    TIM1->CCER |= TIM_CCER_CC4E;

    /* 打开 CH4 比较中断，用来在 PB1 上打标记 */
    __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_CC4);
}

void bsp_pwm_start(void)
{
    /* 三个通道各启一次，HAL 会同时打开主输出和互补输出，并置 MOE */
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);

    /* F4 的 HAL 只管主输出，互补输出要单独打开 */
    TIM1->CCER |= (TIM_CCER_CC1NE | TIM_CCER_CC2NE | TIM_CCER_CC3NE);
}

void bsp_pwm_stop(void)
{
    TIM1->BDTR &= ~TIM_BDTR_MOE;      /* 直接清 MOE，比 HAL 快 */
}

void bsp_pwm_set_duty(uint16_t a, uint16_t b, uint16_t c)
{
    /* 钳到安全上限，超过 80% 低边窗口不够 ADC 用完 */
    if (a > FOC_DUTY_LIMIT) a = FOC_DUTY_LIMIT;
    if (b > FOC_DUTY_LIMIT) b = FOC_DUTY_LIMIT;
    if (c > FOC_DUTY_LIMIT) c = FOC_DUTY_LIMIT;

    /* 千分比 → CCR，除的是刻度不是上限 */
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)a * FOC_PWM_ARR / FOC_DUTY_SCALE);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, (uint32_t)b * FOC_PWM_ARR / FOC_DUTY_SCALE);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, (uint32_t)c * FOC_PWM_ARR / FOC_DUTY_SCALE);
}

/* CH4 比较匹配时会走到这里（每周期一次） */
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_4)
    {
        HAL_GPIO_TogglePin(DBG_MARK_GPIO_Port, DBG_MARK_Pin);
    }
}














































