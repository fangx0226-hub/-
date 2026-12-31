/**
 * @file    control_internal.h
 * @brief   L4 控制层内部契约（子模块初始化/复位与只读访问器）
 * @layer   L4 control
 *
 * 纪律：
 *   - 子模块状态私有 static，跨模块只经本文件声明的只读访问器获取
 *   - 复位只走各子模块 xxx_reset()，由 control.c 统一编排
 *   - 禁止出现寄存器/引脚符号（层规则）
 */

#ifndef CONTROL_INTERNAL_H
#define CONTROL_INTERNAL_H

#include "app_types.h"

/* 子模块生命周期（control.c 编排） */
void stop_mgr_init(void);
void stop_mgr_reset(void);
void speed_planner_init(void);
void speed_planner_reset(void);
void steer_ctrl_init(void);
void steer_ctrl_reset(void);
void diff_ctrl_init(void);
void diff_ctrl_reset(void);
void wheel_pi_init(void);

/* 子模块控制接口 */
void stop_mgr_force_fault(uint8 reason); /* outlet 同 tick 堵转/看门狗联停 */
uint32 stop_mgr_run_ticks(void);         /* 发车后经过的硬件 tick（无符号差） */

/* 子模块只读访问器 */
int16  speed_planner_target_cm_s(void);
int16  steer_ctrl_error(void);
uint16 steer_ctrl_servo_us(void);
int16  diff_ctrl_dv_cm_s(void);
int16  wheel_pi_out_l(void);
int16  wheel_pi_out_r(void);
int16  wheel_pi_meas_l(void);
int16  wheel_pi_meas_r(void);
uint8  wheel_pi_stall_any(void);

#endif /* CONTROL_INTERNAL_H */
