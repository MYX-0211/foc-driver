#ifndef __BSP_TIME_H
#define __BSP_TIME_H

#include <stdint.h>

void     bsp_time_init(void);                        /* 启动 TIM2 */
uint32_t bsp_time_now_us(void);                      /* 当前微秒数 */
uint32_t bsp_time_elapsed_us(uint32_t t_start);      /* 距 t_start 过了多久 */

#endif

