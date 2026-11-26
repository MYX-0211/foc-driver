#ifndef __BSP_PWM_H
#define __BSP_PWM_H

#include <stdint.h>

void bsp_pwm_init(void);                                     /* 上电初始化，不输出 */
void bsp_pwm_start(void);                                    /* 打开六路 */
void bsp_pwm_stop(void);                                     /* 立刻封锁六路 */
void bsp_pwm_set_duty(uint16_t a, uint16_t b, uint16_t c);   /* 千分比 0~1000 */

#endif
