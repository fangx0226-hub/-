/**
 * @file    perception.h
 * @brief   L3 搜线与元素层接口契约（TrackInfo 生产者）
 * @layer   L3 perception
 *
 * 职责：位图 → 基础搜线（findline）→ 元素状态机（cross/ring/ramp/obs/
 *   startline）→ 补线 → 填充 TrackInfo（帧域执行）。
 * 层规则：只向下调用 vision（vision_get_frame）；被 control/scheduler 只读
 *   消费 TrackInfo；禁止反向调用 control，禁止触碰任何寄存器/引脚符号。
 *
 * 元素状态机统一契约（AGENTS 接口约定）：
 *   私有持有 elem_sm_t 实例；五接口（enter/confirm/exit/timeout/reset）；
 *   进入条件 = param 多帧确认；兜底退出 = dist_anchor/tick_cnt 距离与
 *   超时双保险；误判回退 = 自动消元素 + 计数回退。
 */

#ifndef PERCEPTION_H
#define PERCEPTION_H

#include "app_types.h"

/* =====================================================================
 * 一、周期接口（帧域，由 scheduler 主循环调用）
 * ===================================================================== */
void perception_init(void);         /* 状态机/TrackInfo/标定表引用初始化 */
void perception_reset(void);        /* 全部元素状态机复位 + TrackInfo 清无效 */

/* 帧处理主入口（Phase 1 Review 修订项 3：补全里程与时钟输入）：
 *   odom_dist_cm  — 编码器累计总里程，cm（scheduler 10ms 域维护，正向前累加；
 *                   元素状态机距离锚点/兜底退出/记距门控的统一基准）
 *   sys_tick_10ms — 系统 tick 计数（scheduler 10ms 域维护；帧号超龄判定
 *                   img_stale 与状态机 tick 兜底的时基）
 * 流程：vision_get_frame → findline（位测试搜线）→ 元素状态机推进
 *       → 补线 → 填 TrackInfo（帧号一致性校验：帧号停滞/重复帧置
 *       img_stale=1 供控制层降级）。
 * 返回 1=TrackInfo 已更新；0=无新帧。 */
uint8 perception_frame_process(int32 odom_dist_cm, uint32 sys_tick_10ms);

/* 10ms 域帧龄维护：连续无新帧达 param.stale_max_tick 置 TrackInfo.img_stale
 * （调度层每 10ms 无条件调用；TrackInfo 生产者唯一，禁止他模块直改） */
void perception_10ms(uint32 sys_tick_10ms);

/* IMU 角速度注入（调度层 10ms 域从 hal imu_drv 读取后传入；
 * L3 只向下调用 vision，不直接触碰 hal，见层规则） */
void perception_input_imu(int16 gyro_y);

/* TrackInfo 只读消费接口（control 10ms 域取最新就绪帧，不随帧率波动）。
 * 返回内部静态实例地址，仅主循环上下文访问（生产/消费协作式，无并发）。 */
const TrackInfo_t *perception_track(void);

/* =====================================================================
 * 二、元素状态机五接口声明（elem_sm_t 实例由各 element_*.c 私有持有）
 *   enter    ：帧特征满足进入候选 → 返回 1=已置候选（开始多帧确认）
 *   confirm  ：多帧确认（param.cross_confirm_frames 等）→ 返回 1=确认激活
 *   exit     ：特征消失 + 对侧一致性反校验 → 返回 1=已退出（触发 reset）
 *   timeout  ：距离锚点/tick 兜底检查，越界强制退出并计数回退
 *   reset    ：状态机清零（调度层/误判回退统一调用，禁止跨模块散清）
 * ===================================================================== */
#define ELEMENT_SM_API(name)       \
    void   name##_reset(void);     \
    uint8  name##_enter(void);     \
    uint8  name##_confirm(void);   \
    uint8  name##_exit(void);      \
    void   name##_timeout(void)

/* 十字（四帧确认 + 出口双向反校验，GND22 一-3 思想） */
ELEMENT_SM_API(element_cross);

/* 环岛（9 步状态机 + 全步距离兜底 + 误判自动消环 hd_order--，GND22 一-4） */
ELEMENT_SM_API(element_ring);

/* 坡道（图像宽度异常预判 + imu_gyro_y 确认双模，GND22 一-6） */
ELEMENT_SM_API(element_ramp);

/* 障碍（边线突变 + 宽高窗 + 多重反校验 + 记距门控，GND22 一-5/一-7） */
ELEMENT_SM_API(element_obs);

/* 起跑线（宽度骤减定位 + 行内跳变计数确认 + 发车距离门控，GND22 一-3） */
ELEMENT_SM_API(element_startline);

#endif /* PERCEPTION_H */