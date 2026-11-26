#include "bsp_time.h"
#include "tim.h"        /* 为了拿 htim2 */

void bsp_time_init(void)
{
    HAL_TIM_Base_Start(&htim2);
}

uint32_t bsp_time_now_us(void)
{
    return (uint32_t)__HAL_TIM_GET_COUNTER(&htim2);
}

uint32_t bsp_time_elapsed_us(uint32_t t_start)
{
    return bsp_time_now_us() - t_start;      /* 无符号减法，自动处理翻转 */
}

