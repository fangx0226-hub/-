/**
 * @file    diff_ctrl.c
 * @brief   L4 差速外环（Δv = f(err, spd, 元素)，先限幅后映射）
 * @layer   L4 control
 *
 * 继承 GND22_AUDIT 3.3 迁移方案：
 *   V_L = SpeedSet + Δv ; V_R = SpeedSet - Δv
 *   Δv = clamp(diff_k * error / 256, ±diff_dv_max)
 *   - 符号：error 为正（赛道中心偏右）→ 右转 → 左轮加速/右轮减速
 *   - 先限幅后增益（AGENTS 一-2）：∝误差先限幅在 steer_ctrl，再乘 diff_k
 *   - 速度缩放：Δv 按 目标速度/最高档速度 比例缩放，低速差速柔和
 *   - 无效帧/丢图：Δv=0（避免错误差速）
 *   - 元素/速度输入：元素态由 speed_planner 降速，Δv 随速度同步收敛
 */

#include "control.h"
#include "control_internal.h"

static int16 s_dv_cm_s = 0;

void diff_ctrl_init(void)
{
    s_dv_cm_s = 0;
}

void diff_ctrl_reset(void)
{
    s_dv_cm_s = 0;
}

void diff_ctrl_10ms(const TrackInfo_t *track)
{
    int16 e = 0;
    int32 dv = 0;
    int32 max_spd = 0;
    int32 spd = 0;

    if ((track == 0) || (track->valid == 0u) || (track->img_stale != 0u)) {
        s_dv_cm_s = 0;
        return;
    }

    e = steer_ctrl_error();
    dv = ((int32)g_param.diff_k * (int32)e) / 256;

    /* 速度比例缩放：目标速度 / 最高档速度（先限幅，避免低速过差速） */
    max_spd = (int32)g_param.spd_lvl[SPD_IX_FINAL];
    if (max_spd <= 0) {
        max_spd = 1;
    }
    spd = (int32)speed_planner_target_cm_s();
    if (spd < 0) {
        spd = 0;
    }
    if (spd > max_spd) {
        spd = max_spd;
    }
    dv = (dv * spd) / max_spd;

    if (dv > (int32)g_param.diff_dv_max) {
        dv = (int32)g_param.diff_dv_max;
    }
    if (dv < -(int32)g_param.diff_dv_max) {
        dv = -(int32)g_param.diff_dv_max;
    }
    s_dv_cm_s = (int16)dv;
}

int16 diff_ctrl_dv_cm_s(void)
{
    return s_dv_cm_s;
}
