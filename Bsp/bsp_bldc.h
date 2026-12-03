#ifndef __BSP_BLDC_H
#define __BSP_BLDC_H

#include <stdint.h>

void bsp_bldc_step(uint8_t step, uint16_t duty);   /* 六步换相，step: 1~6，duty: 千分比；S8 起只用于 start 的 V1 吸位 */
void bsp_bldc_foc_handover(void);                  /* 六步交棒给 FOC：六路使能、CCR 回 50% */

#endif
