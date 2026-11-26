#ifndef __FOC_MATH_H
#define __FOC_MATH_H

/* ==========================================================================
 * FOC 数学库：Clarke / Park 及其反变换
 *
 * 全部用 static inline 写在头文件里：
 *   - 不需要把 .c 加进 Keil 工程（App 目录已在 IncludePath 中）
 *   - 小函数会被编译器内联，没有函数调用开销
 *
 * 约定：
 *   - 全部使用 float（F407 有单精度 FPU）
 *   - 角度一律用弧度
 *   - 电流单位任意，只要输入输出一致（安培或 ADC 码值都可以）
 *   - Clarke 采用**等幅值**变换（系数 2/3），变换后幅值等于相电流峰值
 * ========================================================================== */

#include <math.h>

#define FOC_SQRT3       1.7320508f
#define FOC_INV_SQRT3   0.5773503f
#define FOC_PI          3.14159265f
#define FOC_2PI         6.28318531f

#define FOC_DEG2RAD(d)  ((d) * 0.017453293f)
#define FOC_RAD2DEG(r)  ((r) * 57.2957795f)

/* --------------------------------------------------------------------------
 * Clarke：三相静止 abc → 两相静止 αβ（等幅值）
 *
 *   iα = ia
 *   iβ = (ia + 2·ib) / √3        ← 由 ia+ib+ic=0 代入化简得到
 *
 * 为什么只用 ia、ib：星形无中线，ic = −ia−ib，第三相不必采
 * -------------------------------------------------------------------------- */
static inline void foc_clarke(float ia, float ib, float *alpha, float *beta)
{
    *alpha = ia;
    *beta  = (ia + 2.0f * ib) * FOC_INV_SQRT3;
}

/* --------------------------------------------------------------------------
 * 反 Clarke：αβ → abc（主要用于自测和算 ic）
 * -------------------------------------------------------------------------- */
static inline void foc_inv_clarke(float alpha, float beta,
                                  float *ia, float *ib, float *ic)
{
    *ia = alpha;
    *ib = -0.5f * alpha + 0.5f * FOC_SQRT3 * beta;
    *ic = -0.5f * alpha - 0.5f * FOC_SQRT3 * beta;
}

/* --------------------------------------------------------------------------
 * Park：两相静止 αβ → 两相旋转 dq
 *
 *   id =  iα·cosθ + iβ·sinθ
 *   iq = −iα·sinθ + iβ·cosθ
 *
 * theta = 转子电角度（d 轴相对 α 轴的角度）
 * 效果：站在转子上看，交流量变成直流量
 * -------------------------------------------------------------------------- */
static inline void foc_park(float alpha, float beta, float theta,
                            float *d, float *q)
{
    float c = cosf(theta);
    float s = sinf(theta);

    *d =  alpha * c + beta * s;
    *q = -alpha * s + beta * c;
}

/* --------------------------------------------------------------------------
 * 反 Park：dq → αβ（SVPWM 之前要用）
 *
 *   iα = id·cosθ − iq·sinθ
 *   iβ = id·sinθ + iq·cosθ
 * -------------------------------------------------------------------------- */
static inline void foc_inv_park(float d, float q, float theta,
                                float *alpha, float *beta)
{
    float c = cosf(theta);
    float s = sinf(theta);

    *alpha = d * c - q * s;
    *beta  = d * s + q * c;
}

/* --------------------------------------------------------------------------
 * SVPWM（min-max 零序注入，等价于七段式）
 *
 *   alpha, beta : 目标电压矢量（αβ 坐标，单位 V）
 *   vdc         : 母线电压（V）
 *   da, db, dc  : 三相占空比（0~1，0.5 是 50%）
 *
 * 原理：
 *   ① 反 Clarke 得到三相电压 va/vb/vc（此时三者之和为 0）
 *   ② 求 vmax、vmin，把中点抬到 (vmax+vmin)/2，使三相关于中点对称
 *   ③ 归一化成占空比
 * -------------------------------------------------------------------------- */
static inline void foc_svpwm(float alpha, float beta, float vdc,
                             float *da, float *db, float *dc)
{
    float va = alpha;
    float vb = -0.5f * alpha + 0.5f * FOC_SQRT3 * beta;
    float vc = -0.5f * alpha - 0.5f * FOC_SQRT3 * beta;

    float vmax = (va > vb) ? va : vb;
    if (vc > vmax) vmax = vc;

    float vmin = (va < vb) ? va : vb;
    if (vc < vmin) vmin = vc;

    float offset = -0.5f * (vmax + vmin);

    va += offset;
    vb += offset;
    vc += offset;

    *da = 0.5f + va / vdc;
    *db = 0.5f + vb / vdc;
    *dc = 0.5f + vc / vdc;
}

#endif /* __FOC_MATH_H */















