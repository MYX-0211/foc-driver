#ifndef __BSP_ADC_H
#define __BSP_ADC_H

#include <stdint.h>

void bsp_adc_init(void);          /* 启动注入组，开始 20 kHz 采样 */
uint16_t bsp_adc_ia(void);        /* A 相电流原始码值 */
uint16_t bsp_adc_ib(void);        /* B 相电流原始码值 */
uint16_t bsp_adc_vbus(void);      /* 母线电压原始码值 */
uint32_t bsp_adc_count(void);     /* 已转换次数：应每秒涨 2 万；不涨 = ADC 冻结，ia/ib 不可信 */
void bsp_adc_calibrate(void);     /* 阻塞 1 s 重标零点；先关 FOC 再调 */

uint16_t bsp_adc_zero_a(void);    /* 当前零点码值（标定 + 运行时跟踪），下面一个同 */
uint16_t bsp_adc_zero_b(void);

#endif


