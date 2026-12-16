/**
 * @file    vision.h
 * @brief   L2 二值化层接口契约（FIFO 读出 + 同步二值化 + ping-pong 位图）
 * @layer   L2 vision
 *
 * 数据流（AGENTS 接口约定）：
 *   camera_drv 场中断锁存帧 → vision_frame_process（本层驱动 camera_drv
 *   的 FIFO 读出原语逐字节拉取）→ 按阈值二值化 → 写入 ping-pong 位图
 *   → 交换缓冲/置就绪标志 → perception 帧域消费。
 *   原始灰度只在 FIFO→位图的流通过程中单字节出现，禁止驻留 MCU RAM。
 *
 * 层规则：只向下调用 hal（camera_drv）；被 perception/scheduler 调用。
 * 帧域运行（~13-15ms 周期允许波动），控制环不依赖本层节拍。
 */

#ifndef VISION_H
#define VISION_H

#include "app_types.h"

/* =====================================================================
 * 一、位图双缓冲（AGENTS 一-1：ping-pong + 完成标志握手，防撕裂防半帧）
 *   g_img_active_idx：最新完成帧的缓冲索引（读方使用）；
 *   写方始终写另一个缓冲，完成后原子交换索引并置 g_img_frame_ready。
 *   定义于 vision.c（Phase 2 实现；本文件仅契约）。
 * ===================================================================== */
extern XDATA uint8 g_img_bitmap[2][IMG_H][IMG_STRIDE];  /* 2 x 2.88KB */
extern uint8       g_img_active_idx;    /* 最新完成帧缓冲索引 0/1 */
extern uint32      g_img_frame_id;      /* 递增帧号（TrackInfo.frame_id 来源） */

/* =====================================================================
 * 二、周期接口（帧域，由 scheduler 主循环调用）
 * ===================================================================== */
void  vision_init(void);             /* 缓冲清零/帧号清零/阈值初始化 */
void  vision_reset(void);            /* 复位帧号与就绪标志（调度层统一调用） */

/* 帧处理主入口：前置 camera_frame_locked() == 1。
 * 流程：camera_fifo_rewind → 逐行拉取（camera_fifo_read_byte）
 *       → 同步二值化（大津/动态阈值或 param.bin_threshold）
 *       → 写入后台缓冲 → 交换 active_idx → 置就绪。
 * 返回 1=新帧入位；0=帧未锁存/异常。
 * 返回后调用方须执行 camera_frame_ack()。 */
uint8 vision_frame_process(void);

/* 就绪查询：1=存在未被 perception 消费的新帧 */
uint8 vision_frame_ready(void);

/* 消费接口（perception 帧域调用）：
 *   取最新完成帧位图指针与帧号；无新帧返回 0 且不更新输出参数。 */
uint8 vision_get_frame(const uint8 **bitmap, uint32 *frame_id);

#endif /* VISION_H */