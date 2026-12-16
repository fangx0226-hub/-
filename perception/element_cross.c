/**
 * @file    element_cross.c
 * @brief   L3 十字元素状态机（多帧确认 + 双向反校验退出 + 距离/超时兜底）
 * @layer   L3 perception
 *
 * 继承 GND22 思想（AGENTS 一-3/一-4）：
 *   - 进入需 cross_confirm_frames 帧连续宽行特征
 *   - 退出既查"宽行特征消失"，又反查对侧边线连续性（near_valid_rows + 双侧丢线少）
 *   - cross_exit_dist_cm / elem_timeout_tick 双兜底，无超时状态禁止存在
 *   - 五接口 ELEMENT_SM_API 统一形态；状态复位只走 element_cross_reset()
 */

#include "perception_internal.h"

static elem_sm_t s_sm = {0, 0, 0, 0, 0};
static uint32    s_last_tick = 0;

/* 本帧十字特征：存在宽行（行宽 ≥ cross_width_ratio_pct 预期值） */
static uint8 cross_feature_present(void)
{
    if (g_pctx.feat.max_width_ratio_pct >= g_param.cross_width_ratio_pct) {
        return 1u;
    }
    if (g_pctx.feat.wide_row_cnt > 0u) {
        return 1u;
    }
    return 0u;
}

/* 双向反校验：宽行消失 + 近端有可信中线 + 两侧丢线未达环岛阈值 */
static uint8 cross_feature_gone(void)
{
    if (cross_feature_present() != 0u) {
        return 0u;
    }
    if (g_pctx.feat.near_valid_rows == 0u) {
        return 0u;
    }
    if ((g_pctx.feat.lost_left_near >= g_param.ring_lost_rows)
        || (g_pctx.feat.lost_right_near >= g_param.ring_lost_rows)) {
        return 0u;
    }
    return 1u;
}

void element_cross_reset(void)
{
    s_sm.step = 0u;
    s_sm.active = 0u;
    s_sm.dist_anchor = 0;
    s_sm.tick_cnt = 0u;
    s_sm.frame_cnt = 0u;
    s_last_tick = g_pctx.tick;
}

uint8 element_cross_enter(void)
{
    if (s_sm.active != 0u) {
        return 1u;
    }
    if (cross_feature_present() == 0u) {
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

uint8 element_cross_confirm(void)
{
    elem_sm_tick(&s_sm, &s_last_tick);
    if (s_sm.active == 0u) {
        return 0u;
    }
    if (s_sm.step == 1u) {
        if (cross_feature_present() != 0u) {
            s_sm.frame_cnt++;
            if (s_sm.frame_cnt >= (uint32)g_param.cross_confirm_frames) {
                s_sm.step = 2u;             /* 已确认 */
                s_sm.dist_anchor = (int16)g_pctx.odom_cm;
                return 1u;
            }
            return 0u;
        }
        /* 确认期内特征消失：候选撤销（误判回退） */
        element_cross_reset();
        return 0u;
    }
    return 1u;
}

uint8 element_cross_exit(void)
{
    if (s_sm.active == 0u) {
        return 0u;
    }
    if (s_sm.step < 2u) {
        return 0u;
    }
    if (cross_feature_gone() != 0u) {
        element_cross_reset();
        return 1u;
    }
    return 0u;
}

void element_cross_timeout(void)
{
    int32 dist_cm = 0;

    elem_sm_tick(&s_sm, &s_last_tick);
    if (s_sm.active == 0u) {
        return;
    }
    dist_cm = g_pctx.odom_cm - (int32)s_sm.dist_anchor;
    if (s_sm.tick_cnt >= g_param.elem_timeout_tick) {
        element_cross_reset();
        return;
    }
    if ((s_sm.step >= 2u) && (dist_cm >= (int32)g_param.cross_exit_dist_cm)) {
        /* 距离兜底：出口距离已过，强制退出 */
        element_cross_reset();
    }
}

uint8 element_cross_active(void)
{
    if ((s_sm.active != 0u) && (s_sm.step >= 2u)) {
        return 1u;
    }
    return 0u;
}

uint8 element_cross_step(void)
{
    return s_sm.step;
}
