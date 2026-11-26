#ifndef __BSP_BLDC_H
#define __BSP_BLDC_H

#include <stdint.h>

void bsp_bldc_init(void);
void bsp_bldc_step(uint8_t step, uint16_t duty);   /* step: 1~6，duty: 千分比 */
void bsp_bldc_probe(void);                         /* S5-a2：测矢量↔扇区对照表 */
void bsp_bldc_closedloop_start(uint16_t duty);
void bsp_bldc_closedloop_stop(void);
void bsp_bldc_on_hall(uint8_t raw);
void bsp_bldc_closedloop_run(void);
void bsp_bldc_set_dir(int8_t dir);                 /* 转向：>0 表A，<0 表B */
void bsp_bldc_dir_test(void);                      /* 闭环：正反两个方向各跑一遍 */
void bsp_bldc_spin_dir(int8_t dir, uint16_t duty_end, uint16_t total_steps);
void bsp_bldc_dir_test_openloop(void);             /* 开环：正反两个方向各跑一遍 */
void bsp_bldc_s5_final(void);                      /* S5 最终演示：开环正反 + 闭环正转 */
void bsp_bldc_s5_both_closedloop(void);            /* 两个方向都闭环（留对比证据） */
void bsp_bldc_foc_handover(void);




#endif

