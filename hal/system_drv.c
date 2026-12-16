/**
 * @file    system_drv.c
 * @brief   L1 系统时钟与 10ms 节拍驱动（逐飞 STC32G144K 开源库绑定）
 * @layer   L1 hal
 *
 * 时钟：clock_init(SYSTEM_CLOCK_96M)（逐飞库标准 96MHz，培训样例同款）
 * 节拍：PIT TIM1 10ms 周期，回调直接挂 scheduler_tick_isr（ISR 只置标志，
 *       禁止阻塞/浮点/遍历，AGENTS 二-2）。
 */

#include "hal_drivers.h"
#include "zf_common_clock.h"
#include "zf_driver_pit.h"

void system_clock_init(void)
{
    clock_init(SYSTEM_CLOCK_96M);
}

void system_tick_init(void (*handler)(void))
{
    if (handler == 0) {
        return;
    }
    /* 定时器组尾名与 hal_config.h SYS_TICK_PIT_NAME 一致：TIM1_PIT */
    pit_ms_init(TIM1_PIT, SYS_TICK_MS, handler);
}
