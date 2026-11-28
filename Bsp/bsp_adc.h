#ifndef __BSP_ADC_H
#define __BSP_ADC_H

#include <stdint.h>

void bsp_adc_init(void);          /* 启动注入转换 */
uint16_t bsp_adc_ia(void);        /* A 相电流原始码值 */
uint16_t bsp_adc_ib(void);        /* B 相电流原始码值 */
uint16_t bsp_adc_vbus(void);      /* 母线电压原始码值 */
uint32_t bsp_adc_count(void);     /* 已转换次数，用来验证 20 kHz */
void bsp_adc_calibrate(void);

uint16_t bsp_adc_zero_a(void);
uint16_t bsp_adc_zero_b(void);
uint16_t bsp_adc_zero_c(void);

#endif


