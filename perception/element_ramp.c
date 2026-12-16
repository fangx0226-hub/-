/**
 * @file    element_ramp.c
 * @brief   L3 坡道元素状态机（图像宽度异常预判 + IMU 角速度多帧确认）
 * @layer   L3 perception
 *
 * 继承 GND22 思想（AGENTS 一-6）：
 *   - 图像预判：行宽异常（≥ ramp_width_ratio_pct）作为进入候选
 *   - IMU 确认：|Y 轴角速度| ≥ ramp_gyro_thr 连续 ramp_confirm_frames 帧
 *   - 退出：宽度恢复 normal 且角速度回落；或 tick 超时兜底
 *   - 复位统一 element_ramp_reset()
 */

#include "perception_internal.h"

static elem_sm_t s_sm = {0, 0, 0, 0, 0};
static uint32    s_last_tick = 0;

/* 图像宽度异常候选 */
static uint8 ramp_width_anomaly(void)
{
    if (g_pctx.feat.max_width_ratio_pct >= g_param.ramp_width_ratio_pct) {
        return 1u;
    }
    return 0u;
}

/* IMU 角速度确认（双向） */
static uint8 ramp_imu_confirmed(void)
{
    int32 gyro = (int32)g_pctx.imu_gyro_y;
    int32 thr = (int32)g_param.ramp_gyro_thr;

    if (thr < 0) {
        thr = -thr;
    }
    if (ABS_I32(gyro) >= thr) {
        return 1u;
    }
    return 0u;
}

void element_ramp_reset(void)
{
    s_sm.step = 0u;
    s_sm.active = 0u;
    s_sm.dist_anchor = 0;
    s_sm.tick_cnt = 0u;
    s_sm.frame_cnt = 0u;
    s_last_tick = g_pctx.tick;
}

uint8 element_ramp_enter(void)
{
    if (s_sm.active != 0u) {
        return 1u;
    }
    if (ramp_width_anomaly() == 0u) {
        return 0u;
    }
    s_sm.step = 1u;
    s_sm.active = 1u;
    s_sm.frame_cnt = 1u;
    s_sm.dist_anchor = (int16)g_pctx.odom_cm;
    s_sm.tick_cnt = 0u;
    s_last_tick = g_pctx.tick;
    return 1u;
}

uint8 element_ramp_confirm(void)
{
    elem_sm_tick(&s_sm, &s_last_tick);
    if (s_sm.active == 0u) {
        return 0u;
    }
    if (s_sm.step == 1u) {
        if ((ramp_width_anomaly() != 0u) && (ramp_imu_confirmed() != 0u)) {
            s_sm.frame_cnt++;
            if (s_sm.frame_cnt >= (uint32)g_param.ramp_confirm_frames) {
                s_sm.step = 2u;
                s_sm.dist_anchor = (int16)g_pctx.odom_cm;
                return 1u;
            }
            return 0u;
        }
        if (ramp_width_anomaly() == 0u) {
            /* 图像特征消失：候选撤销 */
            element_ramp_reset();
            return 0u;
        }
        /* 宽度仍在但 IMU 未确认：保留候选窗，等待连续确认帧 */
        s_sm.frame_cnt = 0u;
        return 0u;
    }
    return 1u;
}

uint8 element_ramp_exit(void)
{
    if (s_sm.active == 0u) {
        return 0u;
    }
    if (s_sm.step < 2u) {
        return 0u;
    }
    if ((ramp_width_anomaly() == 0u) && (ramp_imu_confirmed() == 0u)) {
        element_ramp_reset();
        return 1u;
    }
    return 0u;
}

void element_ramp_timeout(void)
{
    elem_sm_tick(&s_sm, &s_last_tick);
    if (s_sm.active == 0u) {
        return;
    }
    if (s_sm.tick_cnt >= g_param.elem_timeout_tick) {
        element_ramp_reset();
    }
}

uint8 element_ramp_active(void)
{
    if ((s_sm.active != 0u) && (s_sm.step >= 2u)) {
        return 1u;
    }
    return 0u;
}
