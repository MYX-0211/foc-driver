#include "bsp_uart.h"
#include "usart.h"          /* huart3 */
#include <string.h>         /* memcpy */

#define RX_BUF_SIZE  256        /*DMA循环缓冲大小*/
#define LINE_MAX        64      /*单条命令最长字符数*/

static uint8_t  s_rx_buf[RX_BUF_SIZE];       /*DMA循环缓冲区*/
static uint16_t s_rd_pos;                    /*DMA循环缓冲区读指针*/
static char     s_line[LINE_MAX];            /*单条命令缓冲区*/   
static uint16_t s_line_len;                  /*单条命令已经攒了多少字符*/
static volatile uint8_t s_line_ready;        /*单条命令是否已准备好*/

void bsp_uart_init(void)
{
    /* 循环 DMA + 空闲中断：收满一轮自动绕回，空闲时触发回调 */
    HAL_UARTEx_ReceiveToIdle_DMA(&huart3, s_rx_buf, RX_BUF_SIZE);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if(huart == &huart3)
    {
        /* DMA 剩余计数 = 还没搬的字节数；总数减它 = 写指针 */
        uint16_t wr = RX_BUF_SIZE - __HAL_DMA_GET_COUNTER(huart->hdmarx);
        
        while (s_rd_pos != wr) 
        {
            char c = (char)s_rx_buf[s_rd_pos];
            s_rd_pos = (s_rd_pos + 1) % RX_BUF_SIZE;

            if (s_line_ready) continue;              /* ← 上一行没取走，字符全丢弃 */

            if (c == '\r' || c == '\n') 
            {
                if (s_line_len > 0)
                {
                    s_line[s_line_len] = '\0';
                    s_line_ready = 1;
                }
            } 
            else if (s_line_len < LINE_MAX - 1) 
            {
                s_line[s_line_len++] = c;
            }
        }
    }
}

int bsp_uart_get_line(char *out, int max)
{
    if (!s_line_ready) return 0;            /* 还没攒够一行 */

    int n = (s_line_len < max - 1) ? s_line_len : (max - 1);
    memcpy(out, s_line, n);
    out[n] = '\0';

    s_line_len   = 0;                       /* 复位，准备接下一行 */
    s_line_ready = 0;
    return n;
}
























