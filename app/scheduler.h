/**
 * @file    scheduler.h
 * @brief   调度层契约（系统节拍 + 帧域/控制域双域协作调度）
 * @layer   app scheduler（唯一允许调用各模块周期入口的地方）
 *
 * 双域模型（AGENTS 一-14 + 接口约定）：
 *   帧域（~13-15ms，允许波动）：vision_frame_process → perception_frame_process
 *   控制域（固定 10ms）：control 链（stop_mgr→speed_planner→steer→diff→wheel_pi）
 *   两域均在主循环上下文协作执行；ISR 只置标志/锁存数据 → 无共享竞态。
 */

#ifndef SCHEDULER_H
#define SCHEDULER_H

#include "app_types.h"

void scheduler_init(void);     /* 安全锁优先 → 参数加载 → 各层 init → tick 启动 */
void scheduler_run(void);      /* 主循环体，永不返回 */
void scheduler_tick_isr(void); /* 10ms 硬件 tick 中断服务（计数 + 出口看门狗 + 置标志） */
uint32 scheduler_missed_ticks(void); /* 被合并/丢失的硬件 tick 计数（诊断） */

#endif /* SCHEDULER_H */