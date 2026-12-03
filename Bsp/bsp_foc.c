#include "bsp_foc.h"
#include "bsp_adc.h"
#include "bsp_hall.h"
#include "foc_math.h"
#include "foc_config.h"      /* LSB / TRIP 统一从配置拿，不再本地重复定义 */
#include "bsp_time.h"
#include <math.h>
#include "bsp_pwm.h"

/* ---- 电流环参数：整定时只改这四个数 ---- */
#define FOC_KP_DFT    2.0f     /* 上电默认 Kp（V/A）：2026-12-03 阶段 A 定稿，Kp≈4 起振取半 */
#define FOC_KI_DFT  300.0f     /* 上电默认 Ki（V/(A·s)）：2026-12-03 阶段 B/C 定稿，与 100 稳态相同、150 mA 无喘振，取快 */
#define FOC_VQ_MAX    2.0f     /* 输出电压上限；12 V 母线下占空比最多偏 ±17% */
#define FOC_IQ_LPF    0.3f     /* 反馈低通系数，fc = -ln(1-0.3)×20k/2π ≈ 1.1 kHz */
#define FOC_TS      5.0e-5f    /* 控制周期 1/20 kHz */
#define FOC_CAP_N    256       /* 阶跃捕获点数：256 拍 × 50 µs = 12.8 ms */

static volatile float   s_kp = FOC_KP_DFT;     /* 运行时 Kp，串口 kp 命令改 */
static volatile float   s_ki = FOC_KI_DFT;     /* 运行时 Ki，串口 ki 命令改；改时顺带清积分器 */

static volatile float   s_ofs_deg = 25.0f;   /* 角度偏置（度）。2026-11-29 实测：Vq=1.5V 下 Δe 最大区 15~30，取中值 */
static volatile uint8_t s_on;                /* 总开关：1 = 控制环正在写 CCR */
static volatile uint8_t s_mode;              /* 0 = 开环 Vq 直给；1 = 闭环 iq */
static volatile float   s_vq;                /* 开环给定，只有 s_mode==0 用 */
static volatile float   s_iq_ref;            /* 闭环给定：主循环写、中断读 */
static volatile float   s_iq_f;              /* iq 低通后的反馈 */
static float            s_iq_int;            /* 积分器 = 输出电压里"慢的那部分" */
static volatile float   s_id_last, s_iq_last, s_vq_out;   /* 给 status 看 */
static volatile uint32_t s_isr_max_us;       /* bsp_foc_run 耗时历史最大值，µs（看有没有逼近 50 µs 周期） */
static volatile uint32_t s_trip_cnt;         /* 软件过流跳闸次数 */

/* ---- 阶跃捕获：ISR 每拍写、主循环事后读。×1000 存成 int16，±2 A / ±2 V 够用 ---- */
static volatile int16_t  s_cap_iq[FOC_CAP_N];   /* 滤波后 iq，mA（控制器看到的） */
static volatile int16_t  s_cap_raw[FOC_CAP_N];  /* 原始 iq，mA（没滤波的真实电流） */
static volatile int16_t  s_cap_vq[FOC_CAP_N];   /* 本拍输出的 Vq，mV */
static volatile uint16_t s_cap_n;               /* 已记录点数 */
static volatile uint8_t  s_cap_en;              /* 1 = 正在记录；记满后 ISR 自己清 0 */

/* 20 kHz 主控制环，由 ADC 注入完成回调（bsp_adc.c）每拍调一次。
 * 流程：读母线 → 算角度 → 采 ia/ib → Clarke/Park 得 id/iq → 开环直给或 PI 算 Vq
 *      → 反 Park → SVPWM → 写 CCR → 过流兜底。没使能时什么都不做，只计时。 */
void bsp_foc_run(void)
{
    uint32_t t0 = bsp_time_now_us();                 /* 入口时刻，用来量中断耗时 */

    if (s_on)
    {
        float vdc = (float)bsp_adc_vbus() * FOC_VBUS_LSB_V;
        if (vdc < 6.0f)
        {
            bsp_foc_enable(0);                       /* 母线掉了立刻退出 */
        }
        else
        {
            /* ① 角度：霍尔插值角 + 标定偏置 */
            float th = bsp_hall_theta_rad() + s_ofs_deg * 0.0174533f;

            /* ② 电流：原始码减零点，乘每码多少安 */
            float ia = ((float)bsp_adc_ia() - (float)bsp_adc_zero_a()) * FOC_I_LSB_A;
            float ib = ((float)bsp_adc_ib() - (float)bsp_adc_zero_b()) * FOC_I_LSB_A;

            /* ③ Clarke → Park：站在转子上看，ia/ib 变成 id/iq */
            float al, be, id, iq, vq, da, db, dc;
            foc_clarke(ia, ib, &al, &be);
            foc_park(al, be, th, &id, &iq);

            /* ④ 反馈低通：开环也算，status 在开环下同样能看 id/iq */
            s_iq_f    += (iq - s_iq_f) * FOC_IQ_LPF;
            s_id_last  = id;
            s_iq_last  = s_iq_f;

            /* ⑤ 电压给定 */
            if (s_mode == 0)
            {
                vq = s_vq;                           /* 开环：直接给 */
            }
            else
            {
                float err = s_iq_ref - s_iq_f;       /* ★ 符号错就只改这一行 ★ */
                s_iq_int += err * s_ki * FOC_TS;   /* 积分：每拍累一点 */
                if (s_iq_int >  FOC_VQ_MAX) s_iq_int =  FOC_VQ_MAX;   /* 防积分饱和 */
                if (s_iq_int < -FOC_VQ_MAX) s_iq_int = -FOC_VQ_MAX;
                vq = err * s_kp + s_iq_int;        /* P + I */
                if (vq >  FOC_VQ_MAX) vq =  FOC_VQ_MAX;
                if (vq < -FOC_VQ_MAX) vq = -FOC_VQ_MAX;
            }
            s_vq_out = vq;

						/* ⑥ 阶跃捕获：开着就每拍记 3 个数，记满 256 拍自动停。放在这里是因为
             *    本拍的 iq（原始）、s_iq_f（滤波后）、vq（PI 刚算出来）都在手上 */
            if (s_cap_en)
            {
                uint16_t n = s_cap_n;
                s_cap_iq[n]  = (int16_t)(s_iq_f * 1000.0f);
                s_cap_raw[n] = (int16_t)(iq * 1000.0f);
                s_cap_vq[n]  = (int16_t)(vq * 1000.0f);
                n++;
                if (n >= FOC_CAP_N) { n = 0; s_cap_en = 0; }   /* 满了：索引归零、停止，等主循环读 */
                s_cap_n = n;
            }
					
            /* ⑥ 反 Park → SVPWM → 写 CCR，Vd=0 只给 Vq */
            foc_inv_park(0.0f, vq, th, &al, &be);
            foc_svpwm(al, be, vdc, &da, &db, &dc);
            bsp_pwm_set_duty((uint16_t)(da * 1000.0f),
                             (uint16_t)(db * 1000.0f),
                             (uint16_t)(dc * 1000.0f));

            /* ⑦ 软件过流兜底：任一相瞬时值超 2.5 A 立刻关 */
            if (fabsf(ia) > FOC_I_TRIP_A || fabsf(ib) > FOC_I_TRIP_A)
            {
                s_trip_cnt++;
                bsp_foc_enable(0);
            }
        }
    }

    uint32_t dt = bsp_time_now_us() - t0;
    if (dt > s_isr_max_us) s_isr_max_us = dt;        /* 中断耗时上界，status 打印 */
		
}

/* 清零全部状态（不碰寄存器）。start 流程里必调：关断时积分器可能留着旧值，
 * 只有经过这里才能保证下一次起动从干净的 0 开始 */
void bsp_foc_init(void)
{
    s_on = 0;  s_mode = 0;  s_vq = 0.0f;  s_iq_ref = 0.0f;    /* 开关、模式、两个给定 */
    s_iq_f = 0.0f;  s_iq_int = 0.0f;                      /* 反馈滤波值、积分器 */
    s_id_last = 0.0f;  s_iq_last = 0.0f;  s_vq_out = 0.0f; /* 给 status 看的副本 */
    s_isr_max_us = 0;                                     /* 耗时峰值重新统计 */
}

/* 总开关。on=1：从下一拍开始按 s_mode 输出；on=0：清给定和积分器，三路回 50%
 * 零矢量（电机自由停，PWM 仍在跑、ADC 仍在采）。过流跳闸也走这里 */
void bsp_foc_enable(uint8_t on)
{
    s_on = on;
    if (!on)
    {
        s_vq = 0.0f;  s_vq_out = 0.0f;
        s_iq_int = 0.0f;                 /* 关断清积分，下次起动不带旧电压 */
				s_mode = 0;  s_iq_ref = 0.0f;     /* 关断 = 回开环、给定清零 */
        bsp_pwm_set_duty(500, 500, 500); /* 回零矢量 */
    }
}

/* 开环：给 Vq（伏）。会切回 s_mode=0，零点跟踪器才允许工作 */
void bsp_foc_set_vq(float v)
{
    if (!s_on) return;
		s_mode = 0;
    s_vq   = v;
}

/* 闭环：给 iq（安）。首次从开环切入时把当前输出电压塞进积分器，无扰动切换 */
void bsp_foc_set_iq(float a)
{
    if (!s_on) return;
		if (s_mode == 0) s_iq_int = s_vq;	/* 没使能不收命令 */
    s_iq_ref = a;
    s_mode   = 1;
}

uint8_t  bsp_foc_is_on(void)  { return s_on; }         /* 1 = 控制环在跑；下发命令前先查它 */

/* ---- 下面全是只读 getter（set_ofs 除外），给 main.c 的 status/trace 用，不改任何状态 ---- */
float     bsp_foc_isr_max_us(void) { return (float)s_isr_max_us; }
void      bsp_foc_set_ofs(float deg) { s_ofs_deg = deg; }      /* 运行时改角度偏置，度 */
float     bsp_foc_id(void)      { return s_id_last; }
float     bsp_foc_iq(void)      { return s_iq_last; }
float     bsp_foc_vq_out(void)  { return s_vq_out; }
uint32_t  bsp_foc_trip(void)    { return s_trip_cnt; }

/* 零点跟踪安全窗口：开着 + 开环 + 零电压。闭环时 s_vq 不是输出，必须同时看 s_mode */
uint8_t bsp_foc_idle(void)
{
    return s_on && (s_mode == 0) && (s_vq > -1e-3f && s_vq < 1e-3f);
}

/* ---- Kp / Ki 在线整定（串口 kp / ki 命令用） ---- */
void bsp_foc_set_kp(float k) { s_kp = k; }            /* 单个 float 赋值是原子的，不用关中断 */
void bsp_foc_set_ki(float k)                          /* 改 Ki 顺带清积分器：纯 P 阶段不能带着上次积分剩的电压 */
{
    __disable_irq();                                  /* 两个赋值一口气做完，防 ISR 插在中间读到一半 */
    s_ki = k;
    s_iq_int = 0.0f;
    __enable_irq();
}
float bsp_foc_kp(void) { return s_kp; }
float bsp_foc_ki(void) { return s_ki; }

/* ---- 阶跃捕获：主循环先 cap_start，再 set_iq 下阶跃；记满后用下面三个 getter 读 ---- */
void bsp_foc_cap_start(void)
{
    __disable_irq();                                  /* 清计数 + 开使能必须原子，否则 ISR 可能按旧索引写 */
    s_cap_n = 0;
    s_cap_en = 1;
    __enable_irq();
}
uint8_t bsp_foc_cap_done(void)       { return (s_cap_en == 0); }   /* 1 = 256 拍记满 */
int16_t  bsp_foc_cap_iq(uint16_t i)  { return s_cap_iq[i]; }       /* 滤波后 iq，mA */
int16_t  bsp_foc_cap_raw(uint16_t i) { return s_cap_raw[i]; }      /* 原始 iq，mA */
int16_t  bsp_foc_cap_vq(uint16_t i)  { return s_cap_vq[i]; }       /* 输出 Vq，mV */
