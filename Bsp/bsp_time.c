#include "bsp_time.h"
#include "tim.h"        /* 为了拿 htim2 */

/* 上电调用一次：启动 TIM2 当微秒时基 */
void bsp_time_init(void)
{
    HAL_TIM_Base_Start(&htim2);		/* 启动 TIM2 自由计数：PSC=83 → 1 MHz，ARR=2^32−1，不开中断 */
}

/* 读当前微秒时刻（TIM2 计数）。回绕无害：只要用无符号减法算差值 */
uint32_t bsp_time_now_us(void)
{
    return (uint32_t)__HAL_TIM_GET_COUNTER(&htim2);		/* TIM2 当前计数值，1 tick = 1 µs；从 bsp_time_init 起算，约 71.6 分钟回绕一次 */
}
