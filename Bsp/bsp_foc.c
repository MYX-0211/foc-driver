#include "bsp_foc.h"
#include "bsp_adc.h"
#include "bsp_hall.h"
#include "foc_math.h"
#include "bsp_time.h"
#include <stdio.h>
#include "bsp_pwm.h"

#define FOC_I_LSB_A        0.00952f   /* (3.12/4095)/80mV，2026-11-28 实测 Vref=3.12V */
#define FOC_VBUS_LSB_V     0.02065f		/* 12.02V / 582 码，单点标定 */

static volatile float s_ofs_deg = 25.0f;      /* 2026-11-29 实测：Vq=1.5V 下 Δe 最大区 15~30，取中值 */


static volatile uint8_t  s_on;
static volatile float    s_vq;
static volatile uint32_t s_isr_max_us;

void bsp_foc_run(void)
{
    uint32_t t0 = bsp_time_now_us();

    if (s_on)
    {
        float vdc = (float)bsp_adc_vbus() * FOC_VBUS_LSB_V;
        if (vdc < 6.0f) { bsp_foc_enable(0); }   /* 母线掉了立刻退出 */
        else
        {
            float th = bsp_hall_theta_rad() + s_ofs_deg * 0.0174533f;
            float al, be, da, db, dc;

            foc_inv_park(0.0f, s_vq, th, &al, &be);      /* Vd=0，只给 Vq */
            foc_svpwm(al, be, vdc, &da, &db, &dc);
            bsp_pwm_set_duty((uint16_t)(da * 1000.0f),
                             (uint16_t)(db * 1000.0f),
                             (uint16_t)(dc * 1000.0f));
        }
    }

    uint32_t dt = bsp_time_now_us() - t0;
    if (dt > s_isr_max_us) s_isr_max_us = dt;        /* 中断耗时上界，status 打印 */
}

void bsp_foc_init(void)
{
    s_on         = 0;
    s_vq         = 0.0f;
    s_isr_max_us = 0;
}

void bsp_foc_enable(uint8_t on)
{
    s_on = on;
    if (!on)
    {
        s_vq = 0.0f;
        bsp_pwm_set_duty(500, 500, 500);   /* 回零矢量：三路各 50%，电机自由停 */
    }
}

void bsp_foc_set_vq(float v)
{
    s_vq = v;
}

float bsp_foc_isr_max_us(void)
{
    return (float)s_isr_max_us;
}

void bsp_foc_set_ofs(float deg) { s_ofs_deg = deg; }

uint8_t bsp_foc_idle(void)
{   
    /* 只有开环零电压时才允许跟踪；闭环时 s_vq 是输出，不能用来判断 */
    return s_on && (s_mode == 0) && (s_vq > -1e-3f && s_vq < 1e-3f);
}






