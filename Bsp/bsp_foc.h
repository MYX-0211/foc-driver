#ifndef __BSP_FOC_H
#define __BSP_FOC_H
#include <stdint.h>

void  bsp_foc_init(void);
void  bsp_foc_run(void);          /* 20 kHz，挂在 ADC 注入完成回调里 */
void  bsp_foc_enable(uint8_t on);
void  bsp_foc_set_vq(float v);
float bsp_foc_isr_max_us(void);
void bsp_foc_set_ofs(float deg);
uint8_t bsp_foc_idle(void);


#endif
