#include "bsp_hall.h"
#include "main.h"
#include "bsp_time.h"
#include "bsp_bldc.h"

/* ---------------- S4 基础：全项目唯一的圈编号 ----------------
 * 下标 = raw（引脚电平拼的二进制），值 = 扇区号 s。
 * static：只在本文件可见，避免跨文件重名；
 * const ：常量表放 Flash，不占 RAM。
 * 正转真实顺序 raw 4→5→1→3→2→6，对应 s 5→6→1→2→3→4（循环单调）。
 * 0/7 位置填 0：全低/全高在格雷码圈上不存在 = 断线/短路标记。 */
static const uint8_t SECTOR_MAP[8] = {0, 1, 3, 2, 5, 6, 4, 0};

/* volatile：这两个变量"中断里写、主循环里读"，
 * 不加的话编译器可能把主循环的读取优化成寄存器里的旧值。
 * uint8_t 单字节读写在 Cortex-M4 上天然原子，不会读半截。 */
static volatile uint8_t s_raw    = 0;   /* 最近一次合法边沿后的霍尔原始值 */
static volatile uint8_t s_sector = 0;   /* 最近一次合法边沿后的扇区号 s */

/* ---------------- S7 插值状态 ---------------- */
/* uint32_t：µs 时间戳。时基 TIM2 = 1MHz，32 位约 71.6 分钟回绕一次；
 * 无符号减法自动处理回绕（t_now - s_edge_us 回绕后差值依然正确）。 */
static volatile uint32_t s_edge_us;            /* 本扇区起点时刻（最近合法边沿） */
static volatile uint32_t s_width_us = 10000U;  /* 上一个扇区历时 = 速度信息。
                                                * 初值 10ms 的来历：6 扇区×10ms
                                                * = 60ms 电周期 → 16.7Hz ÷ 4 对极
                                                * ≈ 250rpm 的合理预设，第一个合法
                                                * 边沿后就被实测值替换。 */
static volatile int8_t   s_dir      = 1;       /* 旋转方向：+1 正转，-1 反转。
                                                * 预设正转，第一次判向即修正。 */

/* raw → 扇区中心电角度（度）。S4 实测标定：raw4 的中心定为 0°（霍尔零位，对齐 A 轴）。
 * 注意它按 raw 索引，是"角度标定表"，不是第二套圈编号——
 * 圈编号只有 SECTOR_MAP 一套，六步换相和 FOC 共用。
 * 非法行填 0 只是占位，真正防非法靠回调里的提前 return。 */
static const float RAW_CENTER_DEG[8] = {
    0.0f,    /* raw 0：非法 */
    120.0f,  /* raw 1 */
    240.0f,  /* raw 2 */
    180.0f,  /* raw 3 */
    0.0f,    /* raw 4：零位 */
    60.0f,   /* raw 5 */
    300.0f,  /* raw 6 */
    0.0f     /* raw 7：非法 */
};

static volatile uint32_t s_edges, s_err_bad, s_err_jump;
uint32_t bsp_hall_edges(void)    { return s_edges; }
uint32_t bsp_hall_err_bad(void)  { return s_err_bad; }
uint32_t bsp_hall_err_jump(void) { return s_err_jump; }

/* ---------------- 读引脚：raw 的来历 ----------------
 * U/V/W 三个电平各占一个二进制位：U→bit0(权重1)、V→bit1(权重2)、W→bit2(权重4)。
 * |= 是"按位置位"：只置自己那一位，位间不进位，
 * 所以返回值 v 的三个二进制位就是 W、V、U 三个电平本身。
 * 例：U=1,V=0,W=1 → v = 1|4 = 5 = 0b101。 */
static uint8_t read_raw(void)      /* static：只给本文件内部用，不对外暴露 */
{
    uint8_t v = 0;                 /* 先清零，保证没置位的 bit 是 0 */
    if (HAL_GPIO_ReadPin(HALL_U_GPIO_Port, HALL_U_Pin)) v |= 1;  /* U 高 → 置 bit0 */
    if (HAL_GPIO_ReadPin(HALL_V_GPIO_Port, HALL_V_Pin)) v |= 2;  /* V 高 → 置 bit1 */
    if (HAL_GPIO_ReadPin(HALL_W_GPIO_Port, HALL_W_Pin)) v |= 4;  /* W 高 → 置 bit2 */
    return v;                      /* 0~7；0 和 7 物理上不可能，出现即接线故障 */
}

/* ---------------- 初始化 ---------------- */
void bsp_hall_init(void)
{
    s_raw    = read_raw();         /* 上电瞬间转子就停在某个扇区里，先读进来 */
    s_sector = SECTOR_MAP[s_raw];  /* 查表得初始扇区号 */
    s_edge_us  = bsp_time_now_us();/* 关键坑位：必须赋"当前时刻"。
                                    * 若留 0，第一次 dt = now - 0 = 巨大值，
                                    * 插值角度第一步就爆。 */
    s_width_us = 10000U;           /* 速度预设回 10ms（≈250rpm），重复 init 行为一致 */
    s_dir      = 1;                /* 方向预设回正转 */
}

/* ---------------- 两个 getter ----------------
 * 把 static 变量暴露给主循环/串口。volatile 保证每次调用真读内存。 */
uint8_t bsp_hall_raw(void)    { return s_raw; }
uint8_t bsp_hall_sector(void) { return s_sector; }

/* ---------------- EXTI 回调：每个霍尔边沿进来一次（24 次/机械圈） ----------------
 * HAL 把所有 EXTI 线共用这一个回调，所以第一件事是过滤引脚。 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin != HALL_U_Pin &&
        GPIO_Pin != HALL_V_Pin &&
        GPIO_Pin != HALL_W_Pin)
        return;                    /* 不是 PB6/7/8 的中断，不归本模块管，直接走 */

    uint8_t now  = read_raw();     /* 读"三相整体"当前电平组合，不是只看触发引脚 */
    uint8_t sq_n = SECTOR_MAP[now];/* 新状态的扇区号 */
    if (sq_n == 0U)
    {
        s_err_bad++;               /* 非法态 0/7 边沿计数（S5 bad 证据） */
        return;                    /* 0/7 非法边沿：整条忽略！
                                    * s_raw、s_edge_us、s_width_us 全不动，
                                    * glitch 穿过去不留痕迹（比 AI 原版少出错的核心）。 */
    }

    /* 三路电平没变 = 同态抖动，不是换相。
     * 这条必须放在非法态判断之后、算时间之前：
     * 否则每抖一次 s_edge_us 就被清零，角度立刻被打回扇区起点。 */
    if (now == s_raw) return;

    uint32_t t_now = bsp_time_now_us();  /* 本边沿时刻 */
    uint32_t width = t_now - s_edge_us;  /* 上个扇区实际历时 = 当前速度的原始测量。
                                          * 无符号减法，TIM2 回绕也正确。 */

    /* 自适应消隐：宽度不到"上次有效扇区宽度的 1/4"就判为噪声。
     * 固定 100 µs 挡不住拔线后的悬空抖动（周期常在 ms 级），而门限跟速度走就都合适：
     *   静止 s_width≈10 ms → 门限 2.5 ms；1500 rpm 时 1.67 ms → 门限 0.42 ms。
     * 真实换相不可能一个扇区内把速度提到 4 倍，所以不会误杀。
     * 万一 s_width 偏大（例如上电时电机已在转），就丢一拍、下一拍宽度翻倍即可恢复。
     * 必须在 s_edge_us 刷新前返回，时间基准继续从上一真实边沿算起。 */
    if (width < (s_width_us >> 2)) return;

    uint8_t  sq_p  = SECTOR_MAP[s_raw];  /* 上一状态的扇区号 */

    if (sq_p != 0U)                /* 防"上电即非法"的边界：旧状态非法就不判向 */
    {
        /* 圈上步数：uint8_t 先整型提升成 int，差最小 -5，
         * +6U 保证非负，%6 得 0~5：
         *   1 = 正转进一步；5 = 退一步(=-1 mod 6) = 反转；
         *   2/3/4 = 一次跳多格，物理不可能 = 噪声；0 = 状态没变。
         * 编号同加常数 c 时 dn 不变 → 判向只认圈序、不认编号起点 */
        uint8_t dn = (uint8_t)((sq_n - sq_p + 6U) % 6U);
        int8_t  d  = (dn == 1U) ? 1 : ((dn == 5U) ? -1 : 0);  /* 只翻译 1 和 5，其余归 0 */
        if (d == 0 && dn != 0U) s_err_jump++;  /* 跳格噪声计数（dn=0 是同态抖动，不算） */
				if (d != 0)                /* 跳格噪声：方向也不采信 */
        {
            /* 同方向连续两次才采信宽度：防单次抖动污染速度估计。
             * 上限 2 s：手转约 2 rpm 时一个扇区 1.2 s，200 ms 会把慢速全挡掉，
             * w 永远停在初值 10 ms，角度就只会贴扇区端点。
             * 跑起来后扇区时间 1.7~100 ms，这个上限根本不参与判断。 */
            if (d == s_dir && width < 2000000U)
							s_width_us = width;
            s_dir = d;
				}
    }
		s_edge_us = t_now;             /* 时间基准刷新：下一扇区从这里起算 */
    if (now != s_raw) s_edges++;   /* 只数真换相（24/圈），rpm=500ms边沿数×5 的口径 */
    s_raw     = now;               /* 状态前进（原 S4 的 s_raw=now 移进合法分支） */
    s_sector  = sq_n;              /* 扇区号同步前进，六步换相表用它索引 */
		
		bsp_bldc_on_hall(now);   /* 恢复 S5 换相链；非法边沿已在前面 return，不会误换相 */
}
		
/* ---------------- 连续电角度（度）：20kHz 电流环里调用的就是它 ----------------
 * 原理：霍尔只给 60° 粗分辨率，扇区内假设匀速，
 *       用"已过时间 / 上扇区历时"的比例补出扇区内第几度。 */
float bsp_hall_theta_deg(void)
{
    uint32_t dt = bsp_time_now_us() - s_edge_us;  /* 进本扇区已过的时间，回绕安全 */
    uint32_t w  = s_width_us;      /* 用"上一个"扇区历时作速度估计：
                                    * 本扇区还没走完，不能用自己（自指且 frac 恒<1）。 */
    float frac, base;
    if (w < 200U) w = 200U;        /* 下限 200µs/扇区 ≈ 12500rpm，物理达不到，
                                    * 纯兜底：防除零、防噪声造出的超短宽度。 */
    frac = (float)dt / (float)w;   /* 时间比例 = 角度比例（匀速假设） */
    if (frac > 1.0f) frac = 1.0f;  /* 最多推到扇区终点（中心+30°），不外推到 1.5：
                                    * 停转后 dt 无限涨，外推越多静止角度误差越大 */
    base = RAW_CENTER_DEG[s_raw & 7U];  /* 本扇区中心角；&7 防御性掩码（本就 0~7） */
    /* 中心式插值：frac=0 → 中心-30° = 扇区起点；
     *             frac=0.5 → 中心；
     *             frac=1 → 中心+30° = 下一扇区起点。
     * 边沿两侧天然衔接（359→0 连续无跳变），这就是用中心式而非起点式的原因。 */
    if (s_dir >= 0)
        return base + (frac - 0.5f) * 60.0f;   /* 正转：角度递增 */
    else
        return base - (frac - 0.5f) * 60.0f;   /* 反转：镜像，角度递减 */
    /* 返回值约 -30~390°，未归一化，归一化交给 rad 版 */
}

/* ---------------- 连续电角度（弧度）：喂反 Park 的 sinf/cosf ---------------- */
float bsp_hall_theta_rad(void)
{
    float deg = bsp_hall_theta_deg();
    while (deg < 0.0f)    deg += 360.0f;   /* 卷回 [0,360)：反转/起点侧可能为负 */
    while (deg >= 360.0f) deg -= 360.0f;   /* frac 限幅 1.0 时最大 330°，减一次就够，
                                            * while 只是写法保险 */
    return deg * 0.017453293f;     /* π/180 = 0.017453293，度 → 弧度 */
}


