#include "bsp_bldc.h"
#include "tim.h"
#include "foc_config.h"

/* 三相在本步的角色 */
#define PH_OFF   0      /* 悬空：两路都关 */
#define PH_PWM   1      /* 上桥按占空比开关 */
#define PH_LOW   2      /* 上桥 0% → 下桥常通 */

/* 六步换相表：行 = 步号(0~5)，列 = A/B/C 相 */
static const uint8_t STEP_TABLE[6][3] = {
    { PH_PWM, PH_LOW, PH_OFF },   /* 步1: A上PWM, B下通, C悬空 */
    { PH_PWM, PH_OFF, PH_LOW },
    { PH_OFF, PH_PWM, PH_LOW },
    { PH_LOW, PH_PWM, PH_OFF },
    { PH_LOW, PH_OFF, PH_PWM },
    { PH_OFF, PH_LOW, PH_PWM },
};

/* 六步换相：按步号 1~6 查 STEP_TABLE 决定三相各自的角色，直接写 TIM1 的 CCER/CCR。
 *   PH_PWM 相：上桥按占空比开关（下桥互补，死区由硬件插入）
 *   PH_LOW 相：CCR=0 → 上桥 0%、下桥常通
 *   PH_OFF 相：CCxE/CCxNE 都清，两路全关，绕组悬空
 * CCER 先在局部变量里改好、最后一次性写回，避免中途出现半开半关的中间态。
 * S8 起只在 foc_start 里用一次：bsp_bldc_step(1, 100) 给 V1 矢量 10% 把转子吸到已知位置，
 * 然后 bsp_bldc_foc_handover 交给 FOC。六步闭环换相（霍尔查表、对齐斜坡、comm log）已于 12-03 删除 */
void bsp_bldc_step(uint8_t step, uint16_t duty)
{
    if (step < 1 || step > 6) return;                      /* 非法步号直接忽略 */
    if (duty > FOC_DUTY_LIMIT) duty = FOC_DUTY_LIMIT;

    const uint8_t *r = STEP_TABLE[step - 1];               /* 本步三相角色表 */
    uint32_t ccr  = (uint32_t)duty * FOC_PWM_ARR / FOC_DUTY_SCALE;   /* 千分比 → CCR 计数 */
    uint32_t ccer = TIM1->CCER;                            /* 先读出来，改完再写回 */

    for (uint8_t i = 0; i < 3; i++)                        /* i = 0/1/2 → A/B/C 相 */
    {
        uint32_t e_bit  = TIM_CCER_CC1E  << (i * 4);       /* 该相上桥使能位（CCER 每 4 位一相） */
        uint32_t ne_bit = TIM_CCER_CC1NE << (i * 4);       /* 该相下桥使能位 */
        volatile uint32_t *pccr  = (i == 0) ? &TIM1->CCR1 :
                          (i == 1) ? &TIM1->CCR2 : &TIM1->CCR3;   /* 该相的 CCR 地址 */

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

        default:                            /* 悬空 */
            ccer &= ~(e_bit | ne_bit);
            break;
        }
    }

    TIM1->CCER = ccer;
}

/* 六步 → FOC 交接：六路互补全部使能（六步里被清掉的 CCxE/CCxNE 补回来），
 * CCR 回 50%（零矢量起点）。此后 CCR 只由 bsp_foc_run 改写 */
void bsp_bldc_foc_handover(void)
{
    TIM1->CCER |= TIM_CCER_CC1E | TIM_CCER_CC1NE |
                  TIM_CCER_CC2E | TIM_CCER_CC2NE |
                  TIM_CCER_CC3E | TIM_CCER_CC3NE;   /* 六路互补全使能 */
    TIM1->CCR1 = TIM1->CCR2 = TIM1->CCR3 = FOC_PWM_ARR / 2;  /* 50% 零矢量起点 */
}
