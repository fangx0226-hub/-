/**
 * @file    element_startline.c
 * @brief   L3 起跑线元素状态机（宽度骤减定位 + 行内跳变计数 + 发车距离门控）
 * @layer   L3 perception
 *
 * 继承 GND22 思想（AGENTS 一-3/一-4）：
 *   - 发车距离门控：仅 odom ≥ startline_min_dist_cm 后启用（防发车自停）
 *   - 多特征确认：近端行宽骤减（≤ startline_width_ratio_pct 预期）
 *     且行内明暗跳变计数 ≥ startline_jump_cnt，连续 startline_confirm_frames 帧
 *   - 距离开窗：确认后保持激活 startline_stop_dist_cm，供 stop_mgr 按里程停车
 *   - 兜底：elem_timeout_tick 超时退出；复位统一 element_startline_reset()
 */

#include "perception_internal.h"

static elem_sm_t s_sm = {0, 0, 0, 0, 0};
static uint32    s_last_tick = 0;

/* 起跑线本帧特征（宽度骤减 + 跳变计数） */
static uint8 startline_feature_present(void)
{
    uint16 ratio = g_pctx.feat.near_width_ratio_pct;

    if (g_pctx.odom_cm < (int32)g_param.startline_min_dist_cm) {
        return 0u;      /* 发车距离门控 */
    }
    if (ratio == 0u) {
        return 0u;
    }
    if (ratio > g_param.startline_width_ratio_pct) {
        return 0u;
    }
    if (g_pctx.feat.start_jump_cnt < g_param.startline_jump_cnt) {
        return 0u;
    }
    return 1u;
}

void element_startline_reset(void)
{
    s_sm.step = 0u;
    s_sm.active = 0u;
    s_sm.dist_anchor = 0;
    s_sm.tick_cnt = 0u;
    s_sm.frame_cnt = 0u;
    s_last_tick = g_pctx.tick;
}

uint8 element_startline_enter(void)
{
    if (s_sm.active != 0u) {
        return 1u;
    }
    if (startline_feature_present() == 0u) {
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

uint8 element_startline_confirm(void)
{
    elem_sm_tick(&s_sm, &s_last_tick);
    if (s_sm.active == 0u) {
        return 0u;
    }
    if (s_sm.step == 1u) {
        if (startline_feature_present() != 0u) {
            s_sm.frame_cnt++;
            if (s_sm.frame_cnt >= (uint32)g_param.startline_confirm_frames) {
                s_sm.step = 2u;
                s_sm.dist_anchor = (int16)g_pctx.odom_cm;
                return 1u;
            }
            return 0u;
        }
        element_startline_reset();
        return 0u;
    }
    return 1u;
}

uint8 element_startline_exit(void)
{
    int32 dist_cm = 0;

    if (s_sm.active == 0u) {
        return 0u;
    }
    if (s_sm.step < 2u) {
        return 0u;
    }
    dist_cm = g_pctx.odom_cm - (int32)s_sm.dist_anchor;
    /* 开窗期满（滑行停车距离已走完）：复位，避免重复触发 */
    if (dist_cm >= (int32)g_param.startline_stop_dist_cm) {
        element_startline_reset();
        return 1u;
    }
    return 0u;
}

void element_startline_timeout(void)
{
    elem_sm_tick(&s_sm, &s_last_tick);
    if (s_sm.active == 0u) {
        return;
    }
    if (s_sm.tick_cnt >= g_param.elem_timeout_tick) {
        element_startline_reset();
    }
}

uint8 element_startline_active(void)
{
    if ((s_sm.active != 0u) && (s_sm.step >= 2u)) {
        return 1u;
    }
    return 0u;
}
