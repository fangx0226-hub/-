/**
 * @file    control.h
 * @brief   L4 决策与控制层接口契约（固定 10ms 调度节拍，与图像帧率解耦）
 * @layer   L4 control
 *
 * 节拍纪律（AGENTS 一-14）：steer_ctrl / diff_ctrl / wheel_pi 一律由调度层
 *   以 10ms 固定 tick 驱动，消费 perception_track() 最新就绪的 TrackInfo；
 *   禁止任何控制环（尤其 D 项）挂在图像帧域。
 * 层规则：只向下调用 hal（servo/motor/encoder/imu）；禁止出现任何寄存器/
 *   引脚符号；禁止被 perception/vision 反向调用。
 */

#ifndef CONTROL_H
#define CONTROL_H

#include "app_types.h"

/* =====================================================================
 * 一、层总入口（scheduler 10ms 域调用，唯一周期入口）
 *   control_10ms 内部编排顺序：
 *     guard → stop_mgr → speed_planner → steer_ctrl → diff_ctrl
 *     → outlet(targets) → wheel_pi → outlet(publish)
 *   停车安全锁（AGENTS 一-13）经 outlet_force_zero() 强制 PWM=0/舵机回中。
 * ===================================================================== */
void control_init(void);    /* 各子模块初始化；stop_mgr 置 CAR_IDLE */
void control_reset(void);   /* 全子模块复位（调度层发车前统一调用） */
void control_10ms(const TrackInfo_t *track, uint32 now_tick); /* 10ms 固定节拍总入口 */
uint32 control_now_tick(void); /* 硬件 10ms tick 基准（无符号差值超时） */

/* 调度层共享里程查询（10ms 域维护，帧域透传 perception） */
int32  control_odom_cm(void);

/* =====================================================================
 * 二、安全锁与状态查询（scheduler 骨架/IAP 前置校验消费）
 * ===================================================================== */
CarState_e stop_mgr_state(void);  /* 当前车辆状态（静态初始化 CAR_IDLE） */
uint8      stop_mgr_reason(void); /* 最近停车/故障原因（StopReason_e） */
void       wheel_pi_reset(void);  /* 双轮 PI 积分持续清零（停车态义务） */

/* =====================================================================
 * 三、子模块接口（正常由 control_10ms 内部编排；Phase 3 定时契约）
 * ===================================================================== */

/* --- stop_mgr：发车/停车/安全（含计时停车、堵转联停、失线停车） --- */
void stop_mgr_10ms(int16 enc_l, int16 enc_r,
                   const TrackInfo_t *track, int32 odom_cm);

/* --- speed_planner：优先级链 + 历史路型预减速 --- */
/* 历史路型队列：定长 16 环形缓冲 + 位掩码索引 + 编码器直道距离门控，
 * 结构与实现集中于本模块，禁止散落（AGENTS 接口约定）。 */
void speed_planner_10ms(const TrackInfo_t *track);

/* --- steer_ctrl：动态前瞻 + 误差限幅链 + 定点变增益 PD --- */
/* 三输入前瞻：速度查表(fore_table) + 误差二次偏移 + 元素覆盖。 */
void steer_ctrl_10ms(const TrackInfo_t *track);

/* --- diff_ctrl：外环差速 Δv = f(err, spd, 元素) --- */
void diff_ctrl_10ms(const TrackInfo_t *track);

/* --- wheel_pi：左右轮独立 PI（真抗饱和 + 独立堵转判定） --- */
/* 目标速度由 outlet_targets() 限幅后传入 */
void wheel_pi_10ms(int16 tgt_l_cm_s, int16 tgt_r_cm_s,
                   int16 enc_l, int16 enc_r);

#endif /* CONTROL_H */
