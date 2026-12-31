/**
 * @file    debug_uart.c
 * @brief   L1 调试串口发送占位实现（黑匣子转储出口，非阻塞反压语义）
 * @layer   L1 hal
 *
 * TODO(LOCK)：调试串口引脚与波特率尚未在 config/hal_config.h 锁定
 *   （见 README 硬件待锁定项）。锁定后改为逐飞库 UART 非阻塞发送/发送队列：
 *   - 不得在 10ms 控制域阻塞等待（AGENTS 二-2/二-13）；
 *   - 仅每当前缓冲可接收时才返回 1，否则返回 0 由 log_dump_step 保留重试。
 * 当前占位实现返回 0（未消费）：黑匣子记录保持待发，不静默丢弃。
 */

#include "hal_drivers.h"

uint8 debug_uart_send_bytes(const uint8 *data, uint16 len)
{
    (void)data;
    (void)len;
    return 0u;
}
