#ifndef __BSP_UART_H
#define __BSP_UART_H

#include <stdint.h>

void bsp_uart_init(void);                      /* 启动 DMA 接收，开空闲中断 */
void bsp_uart_write(const uint8_t *buf, uint16_t len);   /* 阻塞发送一段数据 */
int  bsp_uart_get_line(char *out, int max);    /* 取一整行：有则返回长度，无则 0 */

#endif
