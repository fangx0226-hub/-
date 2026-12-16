/**
 * @file    element_obs.c
 * @brief   L3 障碍元素状态机（边线跳变 + 宽高窗反校验 + 编码器距离窗门控）
 * @layer   L3 perception
 *
 * 继承 GND22 思想（AGENTS 一-4/一-5/一-7）：
 *   - 进入：相邻有效行边线跳变 ≥ obs_jump_px，且近端行宽处于正常窗
 *   - 门控：候选与激活全过程受 obs_dist_win_cm 编码器位置窗约束
 *     （低置信度特征必须用编码器距离门控，禁止无限期挂起）
 *   - 退出：跳变特征消失 + 对侧边线一致性（track.valid + 低丢线）反校验
 *   - 兜底：距离窗越界 / elem_timeout_tick 超时强制复位
 */

#include "perception_internal.h"

static elem_sm_t s_sm = {0, 0, 0, 0, 0};
static uint32    s_last_tick = 0;

/* 跳变候选特征 */
static uint8 obs_jump_feature(void)
{
    if (g_pctx.feat.edge_jump_px >= g_param.obs_jump_px) {
        return 1u;
    }
    return 0u;
}

/* 宽高窗反校验：近端行宽不能异常宽（十字/坡道）也不能异常窄（起跑线） */
static uint8 obs_width_window_ok(void)
{
    uint16 ratio = g_pctx.feat.near_width_ratio_pct;

    if (ratio == 0u) {
        return 0u;
    }
    if (ratio >= g_param.cross_width_ratio_pct) {
        return 0u;
    }
    if (ratio <= g_param.startline_width_ratio_pct) {
        return 0u;
    }
    return 1u;
}

void element_obs_reset(void)
{
    s_sm.step = 0u;
    s_sm.active = 0u;
    s_sm.dist_anchor = 0;
    s_sm.tick_cnt = 0u;
    s_sm.frame_cnt = 0u;
    s_last_tick = g_pctx.tick;
}

uint8 element_obs_enter(void)
{
    if (s_sm.active != 0u) {
        return 1u;
    }
    if (obs_jump_feature() == 0u) {
        return 0u;
    }
    if (obs_width_window_ok() == 0u) {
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

uint8 element_obs_confirm(void)
{
    int32 dist_cm = 0;

    elem_sm_tick(&s_sm, &s_last_tick);
    if (s_sm.active == 0u) {
        return 0u;
    }
    dist_cm = g_pctx.odom_cm - (int32)s_sm.dist_anchor;
    if (s_sm.step == 1u) {
        if (dist_cm > (int32)g_param.obs_dist_win_cm) {
            /* 编码器位置窗越界：候选误判，复位 */
            element_obs_reset();
            return 0u;
        }
        if ((obs_jump_feature() != 0u) && (obs_width_window_ok() != 0u)) {
            s_sm.frame_cnt++;
            if (s_sm.frame_cnt >= (uint32)g_param.obs_confirm_frames) {
                s_sm.step = 2u;
                s_sm.dist_anchor = (int16)g_pctx.odom_cm;
                return 1u;
            }
            return 0u;
        }
        if (obs_jump_feature() == 0u) {
            element_obs_reset();
            return 0u;
        }
        return 0u;
    }
    return 1u;
}

uint8 element_obs_exit(void)
{
    if (s_sm.active == 0u) {
        return 0u;
    }
    if (s_sm.step < 2u) {
        return 0u;
    }
    /* 双向反校验：跳变消失 + 当前帧有效 + 两侧边线基本连续 */
    if ((obs_jump_feature() == 0u)
        && (g_pctx.track->valid != 0u)
        && (g_pctx.feat.lost_left_near == 0u)
        && (g_pctx.feat.lost_right_near == 0u)) {
        element_obs_reset();
        return 1u;
    }
    return 0u;
}

void element_obs_timeout(void)
{
    int32 dist_cm = 0;

    elem_sm_tick(&s_sm, &s_last_tick);
    if (s_sm.active == 0u) {
        return;
    }
    dist_cm = g_pctx.odom_cm - (int32)s_sm.dist_anchor;
    if (s_sm.tick_cnt >= g_param.elem_timeout_tick) {
        element_obs_reset();
        return;
    }
    if ((s_sm.step >= 2u) && (dist_cm >= (int32)g_param.obs_dist_win_cm)) {
        element_obs_reset();
    }
}

uint8 element_obs_active(void)
{
    if ((s_sm.active != 0u) && (s_sm.step >= 2u)) {
        return 1u;
    }
    return 0u;
}
