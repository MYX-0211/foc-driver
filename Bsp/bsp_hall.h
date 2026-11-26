#ifndef __BSP_HALL_H
#define __BSP_HALL_H

#include <stdint.h>

void    bsp_hall_init(void);       /* 上电调用一次：读初始状态、初始化插值变量 */
uint8_t bsp_hall_raw(void);        /* 读当前霍尔原始值 0~7（串口调试用） */
uint8_t bsp_hall_sector(void);     /* 读当前扇区号 s 1~6（0=非法） */
float   bsp_hall_theta_deg(void);  /* 连续电角度，度，约 -30~390，未归一化 */
float   bsp_hall_theta_rad(void);  /* 连续电角度，弧度，0~2π（喂反 Park 用） */
uint32_t bsp_hall_edges(void);     /* 真换相边沿计数（24/圈），rpm=500ms边沿数×5 */
uint32_t bsp_hall_err_bad(void);   /* 非法态 0/7 边沿计数 */
uint32_t bsp_hall_err_jump(void);  /* 跳格（dn=2/3/4）噪声边沿计数 */

#endif
