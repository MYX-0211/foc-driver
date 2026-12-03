#include "bsp_uart.h"
#include "usart.h"          /* huart3 */
#include <string.h>         /* memcpy */

/* 串口接收：DMA 循环模式 + 空闲(IDLE)中断。
 * DMA 在后台不停把收到的字节搬进 256 字节环形缓冲，不需要 CPU 管；
 * 线路空闲（或半满/全满）时 HAL 进 RxEventCallback，把"读指针→写指针"之间的新字节
 * 按 \r / \n 切成一行行存好；主循环用 bsp_uart_get_line 取整行命令。
 * 发送不在这里：printf 经 main.c 的 fputc 逐字节阻塞发 */

#define RX_BUF_SIZE  256        /*DMA循环缓冲大小*/
#define LINE_MAX        64      /*单条命令最长字符数*/

static uint8_t  s_rx_buf[RX_BUF_SIZE];       /*DMA循环缓冲区*/
static uint16_t s_rd_pos;                    /*DMA循环缓冲区读指针*/
static char     s_line[LINE_MAX];            /*单条命令缓冲区*/   
static uint16_t s_line_len;                  /*单条命令已经攒了多少字符*/
static volatile uint8_t s_line_ready;        /*单条命令是否已准备好*/

/* 上电调用一次：启动 DMA 循环接收 + 空闲中断，之后不再碰 HAL 接收 API */
void bsp_uart_init(void)
{
    /* 循环 DMA + 空闲中断：收满一轮自动绕回，空闲时触发回调 */
    HAL_UARTEx_ReceiveToIdle_DMA(&huart3, s_rx_buf, RX_BUF_SIZE);
}

/* HAL 回调：收到一批字节或线路空闲时进这里（中断上下文）。
 * 把环形缓冲里读指针→写指针之间的新字节逐个取出，攒成一行 */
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

/* 主循环调用：取一行命令（已去掉 \r\n，补了 '\0'）。有则返回长度，没有返回 0 */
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
