#ifndef __BSP_FOC_H
#define __BSP_FOC_H
#include <stdint.h>

void     bsp_foc_init(void);         /* 清零全部状态，start 时调 */
void     bsp_foc_run(void);          /* 20 kHz 主控制环，挂在 ADC 注入完成回调里 */
void     bsp_foc_enable(uint8_t on); /* 总开关：0 = 回 50% 零矢量并清积分 */
void     bsp_foc_set_vq(float v);    /* 开环 Vq，V；会切回开环模式 */
void     bsp_foc_set_iq(float a);    /* 闭环 iq，A；首次切入时无扰动接管 */
float    bsp_foc_isr_max_us(void);   /* 中断耗时历史峰值，µs */
void     bsp_foc_set_ofs(float deg); /* 运行时改角度偏置，度 */
uint8_t  bsp_foc_idle(void);         /* 1 = 开环且零电压，允许零点跟踪 */
float    bsp_foc_id(void);           /* 上一拍 id，A */
float    bsp_foc_iq(void);           /* 上一拍 iq（低通后），A */
float    bsp_foc_vq_out(void);       /* 上一拍真正输出的 Vq，V */
uint32_t bsp_foc_trip(void);         /* 软件过流跳闸计数 */
uint8_t bsp_foc_is_on(void);

void     bsp_foc_set_kp(float k);     /* 在线改 Kp（V/A） */
void     bsp_foc_set_ki(float k);     /* 在线改 Ki（V/(A·s)），同时清积分器 */
float    bsp_foc_kp(void);            /* 当前 Kp */
float    bsp_foc_ki(void);            /* 当前 Ki */
void     bsp_foc_cap_start(void);     /* 开始阶跃捕获：清计数并开使能（原子操作） */
uint8_t  bsp_foc_cap_done(void);      /* 1 = 256 拍记满，可以读了 */
int16_t  bsp_foc_cap_iq(uint16_t i);  /* 第 i 拍滤波后 iq，mA */
int16_t  bsp_foc_cap_raw(uint16_t i); /* 第 i 拍原始 iq，mA */
int16_t  bsp_foc_cap_vq(uint16_t i);  /* 第 i 拍输出 Vq，mV */



#endif

