#ifndef __FOC_CONFIG_H
#define __FOC_CONFIG_H

/* PWM */
#define FOC_PWM_ARR              4200U    /* 计数器数到这里回头，定周期长度（168 MHz ÷ 4200 = 20 kHz 中心对齐） */
#define FOC_DUTY_SCALE      1000U   /* 千分比刻度，1000 = 100%，不变 */
#define FOC_DUTY_LIMIT       700U   /* 原 800：三通道 5.71 µs，只有 70% 占空比才留够半窗 */

/* 电流采样 */
#define FOC_I_TRIP_A              2.5f    /* 超过就立刻关断，保护 MOS */
#define FOC_I_LSB_A     0.00952f  /* A/码 = (3.12 V ÷ 4095) ÷ (4 mΩ 分流 × 20 倍 CSA)；2026-11-28 实测 */
#define FOC_VBUS_LSB_V  0.02065f  /* V/码 = 12.02 V ÷ 582 码，单点标定（分压比 ≈ 27.9:1） */

/* 霍尔 */
#define FOC_POLE_PAIRS              4U    /* 8 极电机的极对数，S9 速度环由边沿速率算 rpm 要用 */

/* 母线保护 —— 目前 bsp_foc.c 里只有一条硬编码 6.0 V 欠压兜底，S10 接入时换成下面两个。
 * 注意：实验母线是 12 V，接入 UV 判定前要按实际母线改阈值，否则 12 V 实验时直接关断 */
#define FOC_VBUS_NOMINAL_V       24.0f    /* 电源额定电压 */
#define FOC_VBUS_OV_V            29.0f    /* 高于它关断：刹车回灌会抬压 */
#define FOC_VBUS_UV_V            18.0f    /* 低于它关断：电源掉了 */

#endif /* __FOC_CONFIG_H */
