#ifndef __FOC_CONFIG_H
#define __FOC_CONFIG_H

/* 时钟 */
#define FOC_SYSCLK_HZ       168000000UL   /* CPU 主频，所有时间计算都按它推 */
#define FOC_TIM1_CLK_HZ     168000000UL   /* TIM1 计数频率，决定 PWM 周期 */
#define FOC_TIM2_CLK_HZ      84000000UL   /* TIM2 计数频率，决定微秒刻度 */

/* PWM */
#define FOC_PWM_FREQ_HZ         20000UL   /* 每秒开关 2 万次，超出人耳 */
#define FOC_PWM_ARR              4200U    /* 计数器数到这里回头，定周期长度 */
#define FOC_PWM_CH4_PULSE        4200U    /* 数到这里发个脉冲，通知 ADC 采样 */
#define FOC_DUTY_SCALE      1000U   /* 千分比刻度，1000 = 100%，不变 */
#define FOC_DUTY_LIMIT       700U   /* 原 800：三通道 5.71 µs，只有 70% 占空比才留够半窗 */


/* 电流采样 */
#define FOC_SHUNT_OHM           0.004f    /* 分流电阻 4mΩ：1A 只压出 4mV */
#define FOC_CSA_GAIN             20.0f    /* 运放放大 20 倍：4mV→80mV，ADC 才读得到 */
#define FOC_ADC_VREF_V            3.3f    /* ADC 满量程电压，读 4095 就是 3.3V */
#define FOC_ADC_FULL_SCALE      4095.0f   /* 12 位 ADC 最大读数 */
#define FOC_I_TRIP_A              2.5f    /* 超过就立刻关断，保护 MOS */
#define FOC_I_LSB_A     0.00952f
#define FOC_VBUS_LSB_V  0.02065f

/* 霍尔 */
#define FOC_POLE_PAIRS              4U    /* 8 极电机的极对数，电角度 = 机械角 × 4 */
#define FOC_HALL_SECTOR_DEG        60U    /* 3 个霍尔把电角度一周切成 6 份 */
#define FOC_HALL_TIMEOUT_US    500000UL   /* 0.5 秒没边沿 = 判定停转 */

/* 串口 */
#define FOC_UART_BAUD          460800UL   /* 每秒约 46KB，够打调试日志 */
#define FOC_SHELL_BUF_SIZE        256U    /* 收命令的缓冲，必须是 2 的幂 */
#define FOC_SHELL_LINE_MAX         64U    /* 一条命令最长多少字符 */

/* 母线保护 */
#define FOC_VBUS_NOMINAL_V       24.0f    /* 电源额定电压 */
#define FOC_VBUS_OV_V            29.0f    /* 高于它关断：刹车回灌会抬压 */
#define FOC_VBUS_UV_V            18.0f    /* 低于它关断：电源掉了 */

#endif /* __FOC_CONFIG_H */

