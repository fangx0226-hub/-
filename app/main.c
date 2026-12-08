/**
 * @file    main.c
 * @brief   最小入口（Phase 1 骨架；总架构师 Review 用）
 * @layer   app
 *
 * 职责边界：main 仅做调度层启动，禁止出现任何业务/寄存器符号
 *   （AGENTS 二-14：层间只经调度器调用）。
 */

#include "scheduler.h"

void main(void)
{
    scheduler_init();       /* 安全锁优先 → 参数 → 各层 init → tick */
    scheduler_run();        /* 主循环，永不返回 */
}