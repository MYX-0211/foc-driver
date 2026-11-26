#include "bsp_bldc.h"
#include "tim.h"
#include "foc_config.h"
#include <stdio.h>
#include "bsp_hall.h"
#include "bsp_adc.h"
#include "bsp_time.h"


/* 三相在本步的角色 */
#define PH_OFF   0      /* 悬空：两路都关 */
#define PH_PWM   1      /* 上桥按占空比开关 */
#define PH_LOW   2      /* 上桥 0% → 下桥常通 */

/* 六步换相表：行 = 步号(0~5)，列 = A/B/C 相 */
static const uint8_t STEP_TABLE[6][3] = {
    { PH_PWM, PH_LOW, PH_OFF },   /* 步1: A上PWM, B下通, C悬空 */
    { PH_PWM, PH_OFF, PH_LOW },   /* 步2 */
    { PH_OFF, PH_PWM, PH_LOW },   /* 步3 */
    { PH_LOW, PH_PWM, PH_OFF },   /* 步4 */
    { PH_LOW, PH_OFF, PH_PWM },   /* 步5 */
    { PH_OFF, PH_LOW, PH_PWM },   /* 步6 */
};

void bsp_bldc_step(uint8_t step, uint16_t duty)
{
    if (step < 1 || step > 6) return;
    if (duty > FOC_DUTY_LIMIT) duty = FOC_DUTY_LIMIT;

    const uint8_t *r = STEP_TABLE[step - 1];
    uint32_t ccr  = (uint32_t)duty * FOC_PWM_ARR / FOC_DUTY_SCALE;
    uint32_t ccer = TIM1->CCER;

    for (uint8_t i = 0; i < 3; i++)
    {
        uint32_t e_bit  = TIM_CCER_CC1E  << (i * 4);   /* CCxE  */
        uint32_t ne_bit = TIM_CCER_CC1NE << (i * 4);   /* CCxNE */
        volatile uint32_t *pccr  = (i == 0) ? &TIM1->CCR1 :
                          (i == 1) ? &TIM1->CCR2 : &TIM1->CCR3;

        switch (r[i])
        {
        case PH_PWM:                        /* 上桥 PWM */
            ccer |= (e_bit | ne_bit);
            *pccr = ccr;
            break;

        case PH_LOW:                        /* 下桥常通 */
            ccer |= (e_bit | ne_bit);
            *pccr = 0;                      /* 上桥 0% → 互补 100% */
            break;

        default:                            /* 悬空：两路都关断 */
            ccer &= ~(e_bit | ne_bit);
            break;
        }
    }

    TIM1->CCER = ccer;
}

void bsp_bldc_init(void)
{
    bsp_bldc_step(1, 0);        /* 停在步 1，占空比 0 */
}

void bsp_bldc_probe(void)
{
    for (uint8_t s = 1; s <= 6; s++)
    {
        bsp_bldc_step(s, 50);            /* 5% 占空比，约 0.6 V，只吸住不转圈 */
        HAL_Delay(600);                  /* 等转子完全吸稳 */

        printf("probe %u  raw=%u  IA=%u IB=%u\r\n",
               (unsigned)s,
               (unsigned)bsp_hall_raw(),
               (unsigned)bsp_adc_ia(),
               (unsigned)bsp_adc_ib());
    }

    bsp_bldc_step(1, 0);                 /* 收尾：占空比归零，不出力 */
    printf("probe done\r\n");
}


/* ==========================================================================
 * 换相表
 *
 * 实测（probe 三次一致）：矢量 → 霍尔扇区
 *   V1(AB)→6  V2(AC)→4  V3(BC)→5  V4(BA)→1  V5(CA)→3  V6(CB)→2
 *
 * 两张表只差"给下一个还是上一个扇区的矢量"，由此决定转向。
 * 两处查表（closedloop_start / on_hall）都只认 s_hall_table 这一个指针，
 * 切方向时不会出现"只改了一半"的问题。
 * ========================================================================== */

/* 表 A：给"下一个扇区"的矢量 */
static const uint8_t HALL_TO_STEP_FWD[8] = {
    0,   /* 0: 非法 */
    5,   /* raw 1 → 矢量 5 */
    1,   /* raw 2 → 矢量 1 */
    6,   /* raw 3 → 矢量 6 */
    3,   /* raw 4 → 矢量 3 */
    4,   /* raw 5 → 矢量 4 */
    2,   /* raw 6 → 矢量 2 */
    0,   /* 7: 非法 */
};

/* 表 B：旋转中给"上一个扇区"的矢量，转向与表 A 相反。
   零速启动由开环斜坡负责，不在稳态换相表里跳过矢量。 */
static const uint8_t HALL_TO_STEP_REV[8] = {
    0,   /* 0: 非法 */
    3,   /* raw 1 → 矢量 3 */
    5,   /* raw 2 → 矢量 5 */
    4,   /* raw 3 → 矢量 4 */
    1,   /* raw 4 → 矢量 1 */
    2,   /* raw 5 → 矢量 2 */
    6,   /* raw 6 → 矢量 6 */
    0,   /* 7: 非法 */
};


/* 当前生效的表，默认表 A */
static const uint8_t *s_hall_table = HALL_TO_STEP_FWD;

/* 设置转向：dir > 0 用表 A，dir < 0 用表 B */
void bsp_bldc_set_dir(int8_t dir)
{
    s_hall_table = (dir >= 0) ? HALL_TO_STEP_FWD : HALL_TO_STEP_REV;
}


/* ==========================================================================
 * 闭环换相
 * ========================================================================== */

static uint32_t s_last_comm_us;    /* 上次换相的时刻，用于消隐 */

static volatile uint8_t  s_cl_en   = 0;   /* 闭环使能 */
static volatile uint16_t s_cl_duty = 0;   /* 闭环占空比 */

/* ---- 换相日志：记录最近 16 次"读到 raw -> 给的 step"，诊断用 ---- */
#define COMM_LOG_N   16
static volatile uint8_t s_log_raw[COMM_LOG_N];
static volatile uint8_t s_log_step[COMM_LOG_N];
static volatile uint8_t s_log_idx;
static volatile uint8_t s_log_total;

static void comm_log(uint8_t raw, uint8_t step)
{
    s_log_raw[s_log_idx]  = raw;
    s_log_step[s_log_idx] = step;
    s_log_idx = (uint8_t)((s_log_idx + 1) % COMM_LOG_N);
    if (s_log_total < 200) s_log_total++;
}

static void comm_log_dump(void)
{
    uint8_t n     = (s_log_total > COMM_LOG_N) ? COMM_LOG_N : s_log_total;
    uint8_t start = (uint8_t)((s_log_idx + COMM_LOG_N - n) % COMM_LOG_N);

    printf("comm log (last %u):\r\n", (unsigned)n);
    for (uint8_t i = 0; i < n; i++)
    {
        uint8_t k = (uint8_t)((start + i) % COMM_LOG_N);
        printf("  raw=%u -> step=%u\r\n",
               (unsigned)s_log_raw[k], (unsigned)s_log_step[k]);
    }
    s_log_total = 0;
}

void bsp_bldc_closedloop_start(uint16_t duty)
{
    if (duty > FOC_DUTY_LIMIT) duty = FOC_DUTY_LIMIT;

    uint8_t was_en = s_cl_en;
    uint8_t r  = bsp_hall_raw();
    uint8_t st = s_hall_table[r];

    s_cl_duty = duty;
    s_cl_en   = 1;

    if (st)
    {
        if (!was_en) comm_log(r, st);   /* 只记录启动第一脚，避免斜坡刷满日志 */

        /* 每次斜坡都重写当前矢量和 CCR。
           若电机已停住，没有新霍尔边沿也能把占空比真正升上去。 */
        bsp_bldc_step(st, duty);
    }
}

void bsp_bldc_closedloop_stop(void)
{
    s_cl_en = 0;
    bsp_bldc_step(1, 0);
}

static volatile uint32_t s_onhall_cnt;      /* on_hall 被调用的次数 */

/* 霍尔中断里调用 */
void bsp_bldc_on_hall(uint8_t raw)
{
    s_onhall_cnt++;

    if (!s_cl_en) return;

    /* 消隐：换相后 500 µs 内不再响应，给转子时间被新矢量拉住
       500 µs 对应 5000 rpm，远高于当前 400 rpm，不会误杀真边沿 */
    uint32_t now = bsp_time_now_us();
    if (now - s_last_comm_us < 500) return;
    s_last_comm_us = now;

    uint8_t st = s_hall_table[raw];
    if (st)
    {
        comm_log(raw, st);           /* 记录每次换相 */
        bsp_bldc_step(st, s_cl_duty);
    }
}


static void bsp_bldc_rev_openloop_start(void);

void bsp_bldc_closedloop_run(void)
{
    if (s_hall_table == HALL_TO_STEP_REV)
    {
        /* 反向零速启动容易停在霍尔吸附边界：先用时间换相拖起来，
           开环结束后不再主动写矢量，等下一个霍尔边沿由标准表接管。 */
        bsp_bldc_rev_openloop_start();

        /* 开环拖动需要 20%；交接完成后斜降到 10%，与正转同工况对比。
           只改 s_cl_duty，换相仍由霍尔中断完成，避免主循环覆盖矢量。 */
        for (uint16_t d = 200; d > 100; d--)
        {
            s_cl_duty = d;
            HAL_Delay(10);
        }
        s_cl_duty = 100;
    }
    else
    {
        /* 正向沿用已经验证的 V1 → V2 对齐 */
        bsp_bldc_step(1, 100);
        HAL_Delay(500);

        bsp_bldc_step(2, 60);
        HAL_Delay(400);

        for (uint8_t i = 0; i < 10; i++)
        {
            uint8_t r1 = bsp_hall_raw();
            HAL_Delay(50);
            if (r1 == bsp_hall_raw()) break;
        }

        uint8_t align_raw = bsp_hall_raw();
        printf("align: raw=%u  dir=A\r\n", (unsigned)align_raw);

        if (align_raw != 4)
        {
            printf("align failed: raw=%u, expect=4\r\n", (unsigned)align_raw);
            bsp_bldc_closedloop_stop();
            return;
        }

        /* 正向闭环 + 占空比斜坡 6% → 10% */
        for (uint16_t d = 60; d <= 100; d++)
        {
            bsp_bldc_closedloop_start(d);
            HAL_Delay(20);
        }
    }

    /* ③ 保持 2 秒，每 500 ms 测一次转速 */
    for (uint8_t i = 0; i < 4; i++)
    {
        uint32_t e1 = bsp_hall_edges();
        HAL_Delay(500);
        uint32_t e2 = bsp_hall_edges();

        /* 500 ms 内的边沿数 × 5 = 每分钟转数（24 边沿/圈） */
        printf("rpm=%lu  IA=%u IB=%u\r\n",
               (unsigned long)((e2 - e1) * 5),
               (unsigned)bsp_adc_ia(),
               (unsigned)bsp_adc_ib());
    }

    /* ④ 停 */
    bsp_bldc_closedloop_stop();
    printf("done edges=%lu bad=%lu jump=%lu onhall=%lu\r\n",
           (unsigned long)bsp_hall_edges(),
           (unsigned long)bsp_hall_err_bad(),
           (unsigned long)bsp_hall_err_jump(),
           (unsigned long)s_onhall_cnt);

    comm_log_dump();                 /* 打印最近 16 次换相 */
}


/* 正反两个方向各跑一遍，一次上电就能测完 */
void bsp_bldc_dir_test(void)
{
    printf("=== dir test: table A then table B ===\r\n");

    bsp_bldc_set_dir(+1);           /* 表 A */
    bsp_bldc_closedloop_run();
    HAL_Delay(1500);                /* 停稳再换方向 */

    bsp_bldc_set_dir(-1);           /* 表 B */
    bsp_bldc_closedloop_run();
    HAL_Delay(1500);

    printf("dir test done\r\n");
}


/* ==========================================================================
 * 开环正反转（S5 的"正反转"判据用这一套）
 *
 * 为什么不用闭环：闭环依赖"给一个矢量、转子被吸到该矢量的吸附点"。
 * 这台电机的 V1 吸附点压在 6|4 扇区边界上，从 V2 的位置给 V1 只走几度，
 * 推不动 -> 没有新的霍尔边沿 -> 换相链断掉。开环是时间驱动、不读霍尔，
 * 不受吸附点分布影响，正反转都稳。
 * ========================================================================== */

/* 微秒级忙等延时
   HAL_Delay 只有 1 ms 精度，步长 8 ms 时误差 12%，直接导致换相频率抖动 */
static void delay_us(uint32_t us)
{
    uint32_t t0 = bsp_time_now_us();
    while (bsp_time_now_us() - t0 < us) { }
}

/* 反向：复用已验证的开环参数完成零速启动，然后等待霍尔边沿接管 */
static void bsp_bldc_rev_openloop_start(void)
{
    s_cl_en = 0;

    bsp_bldc_step(1, 100);
    HAL_Delay(500);

    for (uint16_t i = 0; i < 200; i++)
    {
        uint16_t duty = (uint16_t)(100 + (uint32_t)i * 100U / 200U);
        uint16_t ms   = (uint16_t)(40  - (uint32_t)i * 28U  / 200U);
        uint8_t step  = (uint8_t)(6U - (i % 6U));   /* V6,V5,V4,V3,V2,V1... */

        bsp_bldc_step(step, duty);
        delay_us((uint32_t)ms * 1000U);
    }

    /* 不再调用 closedloop_start()，避免交接瞬间按旧 raw 覆盖当前矢量。
       下一个霍尔边沿会进入 on_hall()，由标准 REV 表完成第一次闭环换相。 */
    /* 开环用20%完成启动；交接后降到10%，与正转闭环保持条件一致 */
    s_cl_duty = 100;
    s_last_comm_us = bsp_time_now_us() - 500U;
    s_cl_en = 1;
    printf("REV handoff: wait hall, closedloop duty=10%%\r\n");
}

void bsp_bldc_spin_dir(int8_t dir, uint16_t duty_end, uint16_t total_steps)
{
    if (total_steps < 6) return;
    if (duty_end > FOC_DUTY_LIMIT) duty_end = FOC_DUTY_LIMIT;
    if (duty_end < 100) duty_end = 100;

    /* 对齐：给 V1，让转子停到一个确定位置再起步 */
    bsp_bldc_step(1, 100);
    HAL_Delay(500);

    for (uint16_t i = 0; i < total_steps; i++)
    {
        /* 占空比从 10% 线性升到 duty_end，步长从 40 ms 线性降到 12 ms
           12 ms 对应 208 rpm，给足余量不至于失步 */
        uint16_t duty = (uint16_t)(100 + (uint32_t)i * (duty_end - 100) / total_steps);
        uint16_t ms   = (uint16_t)(40  - (uint32_t)i * 28 / total_steps);

        uint8_t idx = (uint8_t)(i % 6);
        uint8_t step;

        if (dir > 0)
        {
            step = (uint8_t)(idx + 2);                  /* 2,3,4,5,6,7 */
            if (step > 6) step = (uint8_t)(step - 6);   /* 7 → 1 */
        }
        else
        {
            step = (uint8_t)(6 - idx);                  /* 6,5,4,3,2,1 */
        }

        bsp_bldc_step(step, duty);
        delay_us((uint32_t)ms * 1000U);                 /* 微秒精度，替代 HAL_Delay */
    }

    bsp_bldc_step(1, 0);            /* 收尾：占空比归零 */
    printf("spin dir=%d done\r\n", (int)dir);
}

void bsp_bldc_dir_test_openloop(void)
{
    printf("=== openloop dir test ===\r\n");

    printf("--- FWD ---\r\n");
    bsp_bldc_spin_dir(+1, 200, 200);    /* 20% 上限，208 rpm */
    HAL_Delay(1500);

    printf("--- REV ---\r\n");
    bsp_bldc_spin_dir(-1, 200, 200);
    HAL_Delay(1500);

    printf("openloop dir test done\r\n");
}


/* ==========================================================================
 * S5 最终演示：开环正转 → 开环反转 → 闭环正转
 * 开环负责"双向都能转"，闭环负责"换相表正确"的证据
 * ========================================================================== */
void bsp_bldc_s5_final(void)
{
    printf("=== S5 final ===\r\n");

    printf("--- openloop FWD ---\r\n");
    bsp_bldc_spin_dir(+1, 200, 200);
    HAL_Delay(1500);

    printf("--- openloop REV ---\r\n");
    bsp_bldc_spin_dir(-1, 200, 200);
    HAL_Delay(1500);

    printf("--- closedloop FWD ---\r\n");
    bsp_bldc_set_dir(+1);
    bsp_bldc_closedloop_run();

    printf("=== S5 final done ===\r\n");
}


/* 正转直接闭环；反转先开环启动，再由霍尔边沿接管闭环 */
void bsp_bldc_s5_both_closedloop(void)
{
    printf("=== both directions CLOSEDLOOP ===\r\n");

    printf("--- closedloop FWD ---\r\n");
    bsp_bldc_set_dir(+1);
    bsp_bldc_closedloop_run();
    HAL_Delay(1500);

    printf("--- closedloop REV ---\r\n");
    bsp_bldc_set_dir(-1);
    bsp_bldc_closedloop_run();
    HAL_Delay(1500);

    printf("=== both closedloop done ===\r\n");
}

/* bsp_bldc.c 末尾新增；bsp_bldc.h 加声明 */
void bsp_bldc_foc_handover(void)
{
    s_cl_en = 0;                 /* on_hall 见此立即 return，六步不再写 CCR */
    TIM1->CCER |= TIM_CCER_CC1E | TIM_CCER_CC1NE |
                  TIM_CCER_CC2E | TIM_CCER_CC2NE |
                  TIM_CCER_CC3E | TIM_CCER_CC3NE;   /* 六路互补全使能 */
    TIM1->CCR1 = TIM1->CCR2 = TIM1->CCR3 = FOC_PWM_ARR / 2;  /* 50% 零矢量起点 */
}













