#include "bsp_hall.h"
#include "main.h"
#include "bsp_time.h"

/* raw → 扇区号：全项目唯一圈编号，六步与 FOC 共用。
 * 正转 raw 顺序 4→5→1→3→2→6，扇区号循环单调；
 * raw 0/7 物理不存在，填 0 作断线/短路标记。 */
static const uint8_t SECTOR_MAP[8] = {0, 1, 3, 2, 5, 6, 4, 0};

/* 中断写、主循环读，需 volatile；uint8_t 读写在 M4 上原子 */
static volatile uint8_t s_raw    = 0;   /* 最近合法霍尔原始值 */
static volatile uint8_t s_sector = 0;   /* 最近扇区号 */

/* ---- 角度插值状态（µs 时基 TIM2=1MHz，无符号减法天然回绕安全） ---- */
static volatile uint32_t s_edge_us;            /* 最近合法边沿时刻 */
static volatile uint32_t s_width_us = 10000U;  /* 上一个扇区走了多久（µs），越短转速越高；初值 10 ms ≈ 250 rpm */
static volatile int8_t   s_dir      = 1;       /* +1 正转 / -1 反转，预设正转 */

/* raw → 扇区中心电角度（度）；实测标定 raw4=0°（霍尔零位，对齐 A 轴）。
 * 按 raw 索引的角度标定表，不是第二套圈编号；非法行仅占位。 */
static const float RAW_CENTER_DEG[8] = {
    0.0f,    /* 非法 */
    120.0f,
    240.0f,
    180.0f,
    0.0f,    /* raw 4：零位 */
    60.0f,
    300.0f,
    0.0f     /* 非法 */
};

static volatile uint32_t s_edges, s_err_bad, s_err_jump;   /* 真边沿 / 非法态 / 跳格 三个计数器 */
uint32_t bsp_hall_edges(void)    { return s_edges; }
uint32_t bsp_hall_err_bad(void)  { return s_err_bad; }
uint32_t bsp_hall_err_jump(void) { return s_err_jump; }

/* 读三路霍尔电平拼 raw：U→bit0、V→bit1、W→bit2；0/7 即接线故障 */
static uint8_t read_raw(void)
{
    uint8_t v = 0;
    if (HAL_GPIO_ReadPin(HALL_U_GPIO_Port, HALL_U_Pin)) v |= 1;
    if (HAL_GPIO_ReadPin(HALL_V_GPIO_Port, HALL_V_Pin)) v |= 2;
    if (HAL_GPIO_ReadPin(HALL_W_GPIO_Port, HALL_W_Pin)) v |= 4;
    return v;
}

/* 上电调用一次：读初始霍尔、给插值时间基准赋当前时刻、速度和方向给个预设值 */
void bsp_hall_init(void)
{
    s_raw    = read_raw();         /* 上电先读初始状态 */
    s_sector = SECTOR_MAP[s_raw];
    s_edge_us  = bsp_time_now_us();/* 必须取当前时刻：留 0 会让首次 dt 巨大，插值角度爆掉 */
    s_width_us = 10000U;           /* 速度预设回 10ms≈250rpm */
    s_dir      = 1;
}

/* 对外暴露当前状态 */
uint8_t bsp_hall_raw(void)    { return s_raw; }

/* 霍尔边沿中断（24 次/机械圈）；所有 EXTI 共用回调，先过滤引脚 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin != HALL_U_Pin &&
        GPIO_Pin != HALL_V_Pin &&
        GPIO_Pin != HALL_W_Pin)
        return;                    /* 非霍尔引脚 */

    uint8_t now  = read_raw();     /* 读三相整体电平 */
    uint8_t sq_n = SECTOR_MAP[now];
    if (sq_n == 0U)
    {
        s_err_bad++;
        return;                    /* 非法 0/7 边沿：整条忽略，状态全不动 */
    }

    /* 同态抖动不是换相；必须在刷新时间基准前 return，否则角度被打回起点 */
    if (now == s_raw) return;

    uint32_t t_now = bsp_time_now_us();
    uint32_t width = t_now - s_edge_us;  /* 上扇区实际历时，回绕安全 */

    /* 自适应消隐：宽度不足上扇区 1/4 判噪声；门限随速度走，
     * 真实换相不可能一个扇区内提速 4 倍，不会误杀；须在刷新时间基准前 return */
    if (width < (s_width_us >> 2)) return;

    uint8_t  sq_p  = SECTOR_MAP[s_raw];

    if (sq_p != 0U)                /* 旧状态非法则不判向 */
    {
        /* 圈上步数 dn：1=正转，5=反转，2/3/4=跳格噪声，0=同态；
         * 只认圈序，不认编号起点 */
        uint8_t dn = (uint8_t)((sq_n - sq_p + 6U) % 6U);
        int8_t  d  = (dn == 1U) ? 1 : ((dn == 5U) ? -1 : 0);
        if (d == 0 && dn != 0U) s_err_jump++;  /* 跳格噪声计数 */
				if (d != 0)                /* 有效方向才更新方向与宽度 */
        {
            /* 同方向连续两次才采信宽度；上限 2s 兼容手转慢速 */
            if (d == s_dir && width < 2000000U)
							s_width_us = width;
            s_dir = d;
				}
    }
		s_edge_us = t_now;             /* 刷新时间基准 */
    if (now != s_raw) s_edges++;   /* 只数真换相（24/圈），rpm=500ms边沿数×5 */
    s_raw     = now;
    s_sector  = sq_n;
		
}
		
/* 连续电角度（度），20kHz 电流环调用：
 * 霍尔只有 60° 分辨率，扇区内假设匀速，按已过时间/上扇区历时插值 */
float bsp_hall_theta_deg(void)
{
    uint32_t dt = bsp_time_now_us() - s_edge_us;  /* 进本扇区已过时间 */
    uint32_t w  = s_width_us;      /* 用上扇区历时估速（本扇区尚未走完） */
    float frac, base;
    if (w < 200U) w = 200U;        /* 下限兜底：防除零/噪声超短宽度 */
    frac = (float)dt / (float)w;
    if (frac > 1.0f) frac = 1.0f;                          /* 只推到扇区终点 */
    if (dt > 20U * w || dt > 500000U) frac = 0.5f;         /* 停转（20 个扇区宽或 0.5 s 没边沿）→ 改用扇区中心，静止力矩不再偏 30° */
    base = RAW_CENTER_DEG[s_raw & 7U];  /* 扇区中心角 */
    /* 中心式插值：frac 0→中心-30°，0.5→中心，1→中心+30°，边沿两侧连续 */
    if (s_dir >= 0)
        return base + (frac - 0.5f) * 60.0f;   /* 正转：递增 */
    else
        return base - (frac - 0.5f) * 60.0f;   /* 反转：递减 */
    /* 返回值未归一化，归一化交给 rad 版 */
}

/* 连续电角度（弧度），喂反 Park 的 sinf/cosf */
float bsp_hall_theta_rad(void)
{
    float deg = bsp_hall_theta_deg();
    while (deg < 0.0f)    deg += 360.0f;   /* 卷回 [0,360) */
    while (deg >= 360.0f) deg -= 360.0f;
    return deg * 0.017453293f;     /* 度 → 弧度 */
}


