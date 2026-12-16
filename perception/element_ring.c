/**
 * @file    element_ring.c
 * @brief   L3 环岛 9 步状态机（单侧丢线多帧确认 + 全步距离兜底 + 误判回退）
 * @layer   L3 perception
 *
 * 继承 GND22 思想（AGENTS 一-4）：
 *   - 进入：单侧连续丢线行数达 ring_lost_rows 且连续 ring_confirm_frames 帧
 *   - 9 步：step1 确认 → step2..9 依次按 ring_d_in1/in2/in3 与
 *     ring_d_out1/out2/out3 距离推进；每步重新记锚点
 *   - 兜底：每步 tick_cnt 超 elem_timeout_tick 或距离异常即退出
 *   - 自愈回退：未走完全程的超时/误判 → s_hd_order--（GND22 hd_order--）
 *   - 复位统一 element_ring_reset()
 */

#include "perception_internal.h"

static elem_sm_t s_sm = {0, 0, 0, 0, 0};
static uint32    s_last_tick = 0;
static int16     s_hd_order = 0;   /* 环岛进入计数（误判回退依据） */
static uint8     s_side = 0;       /* 1=左环（左侧丢线） 2=右环（右侧丢线） */

/* 当前步距离门限（cm）：null-safe，返回 0 表示无距离阶段 */
static uint16 ring_step_limit_cm(uint8 step)
{
    switch (step) {
    case 2u:
        return g_param.ring_d_in1_cm;
    case 3u:
        return g_param.ring_d_in2_cm;
    case 4u:
        return g_param.ring_d_in3_cm;
    case 5u:
        return g_param.ring_d_out1_cm;
    case 6u:
        return g_param.ring_d_out2_cm;
    case 7u:
        return g_param.ring_d_out3_cm;
    case 8u:
        return g_param.ring_d_out1_cm;
    case 9u:
        return g_param.ring_d_out3_cm;
    default:
        return 0u;
    }
}

/* 单侧丢线特征是否仍存在（用于 step1 多帧确认） */
static uint8 ring_side_feature_present(void)
{
    if (s_side == 1u) {
        if (g_pctx.feat.lost_left_near >= g_param.ring_lost_rows) {
            return 1u;
        }
        return 0u;
    }
    if (s_side == 2u) {
        if (g_pctx.feat.lost_right_near >= g_param.ring_lost_rows) {
            return 1u;
        }
        return 0u;
    }
    return 0u;
}

/* 误判回退：消环并递减进入计数（禁止计数下溢） */
static void ring_rollback(void)
{
    if (s_hd_order > 0) {
        s_hd_order--;
    }
    s_sm.step = 0u;
    s_sm.active = 0u;
    s_sm.dist_anchor = 0;
    s_sm.tick_cnt = 0u;
    s_sm.frame_cnt = 0u;
    s_side = 0u;
    s_last_tick = g_pctx.tick;
}

void element_ring_reset(void)
{
    s_sm.step = 0u;
    s_sm.active = 0u;
    s_sm.dist_anchor = 0;
    s_sm.tick_cnt = 0u;
    s_sm.frame_cnt = 0u;
    s_side = 0u;
    s_last_tick = g_pctx.tick;
    s_hd_order = 0;
}

uint8 element_ring_enter(void)
{
    uint8 left_lost = 0;
    uint8 right_lost = 0;

    if (s_sm.active != 0u) {
        return 1u;
    }
    left_lost = g_pctx.feat.lost_left_near;
    right_lost = g_pctx.feat.lost_right_near;
    if ((left_lost < g_param.ring_lost_rows) && (right_lost < g_param.ring_lost_rows)) {
        return 0u;
    }
    if (left_lost >= g_param.ring_lost_rows) {
        s_side = 1u;
    } else {
        s_side = 2u;
    }
    s_sm.step = 1u;
    s_sm.active = 1u;
    s_sm.frame_cnt = 1u;
    s_sm.dist_anchor = (int16)g_pctx.odom_cm;
    s_sm.tick_cnt = 0u;
    s_last_tick = g_pctx.tick;
    return 1u;
}

uint8 element_ring_confirm(void)
{
    int32 dist_cm = 0;
    uint16 limit_cm = 0;

    elem_sm_tick(&s_sm, &s_last_tick);
    if (s_sm.active == 0u) {
        return 0u;
    }
    if (s_sm.step == 1u) {
        if (ring_side_feature_present() != 0u) {
            s_sm.frame_cnt++;
            if (s_sm.frame_cnt >= (uint32)g_param.ring_confirm_frames) {
                s_sm.step = 2u;             /* 确认进环，开始 9 步距离推进 */
                s_sm.dist_anchor = (int16)g_pctx.odom_cm;
                s_sm.tick_cnt = 0u;
                s_hd_order++;
                return 1u;
            }
            return 0u;
        }
        /* 确认期内丢线特征消失：候选撤销（不污染进入计数） */
        s_sm.step = 0u;
        s_sm.active = 0u;
        s_sm.frame_cnt = 0u;
        s_side = 0u;
        return 0u;
    }

    /* step2..9：按距离阈值推进状态步 */
    dist_cm = g_pctx.odom_cm - (int32)s_sm.dist_anchor;
    limit_cm = ring_step_limit_cm(s_sm.step);
    if (limit_cm == 0u) {
        /* 参数异常兜底：直接退出 */
        ring_rollback();
        return 0u;
    }
    if (dist_cm >= (int32)limit_cm) {
        if (s_sm.step >= 9u) {
            /* 出环完成：正常复位（不扣进入计数） */
            s_sm.step = 0u;
            s_sm.active = 0u;
            s_sm.dist_anchor = 0;
            s_sm.tick_cnt = 0u;
            s_sm.frame_cnt = 0u;
            s_side = 0u;
            return 0u;
        }
        s_sm.step++;
        s_sm.dist_anchor = (int16)g_pctx.odom_cm;
        s_sm.tick_cnt = 0u;
    }
    return 1u;
}

uint8 element_ring_exit(void)
{
    if (s_sm.active == 0u) {
        return 0u;
    }
    if (s_sm.step < 5u) {
        return 0u;      /* 进环段不以线特征提前退出，交给距离/超时 */
    }
    /* 出环段双向校验：双侧边线恢复正常且近端可信 → 提前退出 */
    if ((g_pctx.feat.near_valid_rows > 0u)
        && (g_pctx.feat.lost_left_near == 0u)
        && (g_pctx.feat.lost_right_near == 0u)
        && (g_pctx.track->valid != 0u)) {
        s_sm.step = 0u;
        s_sm.active = 0u;
        s_sm.dist_anchor = 0;
        s_sm.tick_cnt = 0u;
        s_sm.frame_cnt = 0u;
        s_side = 0u;
        return 1u;
    }
    return 0u;
}

void element_ring_timeout(void)
{
    elem_sm_tick(&s_sm, &s_last_tick);
    if (s_sm.active == 0u) {
        return;
    }
    /* 距离兜底在 confirm() 每帧按 ring_step_limit_cm 推进；
     * 本函数负责 tick 超时兜底 + 误判回退（hd_order--） */
    if (s_sm.tick_cnt >= g_param.elem_timeout_tick) {
        ring_rollback();
    }
}

uint8 element_ring_active(void)
{
    if ((s_sm.active != 0u) && (s_sm.step >= 2u)) {
        return 1u;
    }
    return 0u;
}

uint8 element_ring_step(void)
{
    return s_sm.step;
}

int16 element_ring_order(void)
{
    return s_hd_order;
}

uint8 element_ring_side(void)
{
    return s_side;
}
