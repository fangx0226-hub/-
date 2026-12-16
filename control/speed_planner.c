/**
 * @file    speed_planner.c
 * @brief   L4 速度规划（优先级链 + 定长 16 环形历史路型队列 + 长直道预减速）
 * @layer   L4 control
 *
 * 继承 GND22 思想（AGENTS 一-9/一-10）：
 *   - 元素→速度映射用显式优先级链：
 *     颠簸 > 起跑线(冲线) > 环岛 > 坡道 > 障碍 > 十字 > 超直 > 短直 > 弯道
 *   - 历史路型队列：固定长度 16 环形缓冲，位掩码索引
 *     idx = (idx + 1) & 0x0F（禁止动态长度/整体移位）
 *   - 编码器直道距离门控：连续直道里程 ≥ history_gate_cm 才标记
 *     ROAD_STRAIGHT_LONG，其后遇障碍/弯道额外预减速 pre_decel_sub
 *   - 速度目标按 spd_accel_step 每 10ms 斜坡变化（培训 5.2.4）
 *   - 全部阈值/档位来自 g_param，无 float
 */

#include "control.h"
#include "control_internal.h"

/* 定长历史路型队列（AGENTS 一-9：16 项位掩码环形缓冲） */
#define ROAD_HIST_N        16
#define ROAD_HIST_MASK     0x0Fu

#define ROAD_CLASS_NONE        0u
#define ROAD_CLASS_STRAIGHT    1u
#define ROAD_CLASS_LONG        2u
#define ROAD_CLASS_CURVE       3u
#define ROAD_CLASS_ELEMENT     4u

/* =====================================================================
 * 内部状态（全部私有 static，复位走 speed_planner_reset）
 * ===================================================================== */
static XDATA uint8 s_hist[ROAD_HIST_N];
static uint8  s_hist_idx = 0u;
static int32  s_last_odom_cm = 0;
static uint32 s_straight_cm = 0u;
static int16  s_target_cm_s = 0;

/* =====================================================================
 * 内部工具
 * ===================================================================== */
static void hist_push(uint8 cls)
{
    s_hist[s_hist_idx] = cls;
    s_hist_idx = (uint8)((s_hist_idx + 1u) & ROAD_HIST_MASK);
}

static uint8 hist_has_long_straight(void)
{
    uint8 i = 0;

    for (i = 0; i < (uint8)ROAD_HIST_N; i++) {
        if (s_hist[i] == ROAD_CLASS_LONG) {
            return 1u;
        }
    }
    return 0u;
}

/* 规划器用误差估计：前瞻行中线 - 车体参考列（无 float） */
static int16 planner_error(const TrackInfo_t *track)
{
    uint8 row = 0;
    uint16 r = 0;
    int16 e = 0;

    if (track == 0) {
        return 0;
    }
    r = g_param.line_foresight_row;
    if (r < (uint16)ROW_FAR) {
        r = (uint16)ROW_FAR;
    }
    if (r > (uint16)ROW_NEAR) {
        r = (uint16)ROW_NEAR;
    }
    /* 从前瞻行向近端寻找最近有效中线（无有效行返回 0） */
    for (row = (uint8)r; row <= (uint8)ROW_NEAR; row++) {
        if (track->midline[row] != LINE_LOST) {
            e = (int16)track->midline[row] - (int16)g_param.line_ref_col;
            return e;
        }
    }
    return 0;
}

/* 速度斜坡：每 tick 最多变化 spd_accel_step，desired=0 时降到 0 */
static void target_ramp(int16 desired)
{
    int32 cur = (int32)s_target_cm_s;
    int32 des = (int32)desired;
    int32 step = (int32)g_param.spd_accel_step;
    int32 nxt = 0;

    if (step <= 0) {
        step = 1;
    }
    if (des > (cur + step)) {
        nxt = cur + step;
    } else if (des < (cur - step)) {
        nxt = cur - step;
    } else {
        nxt = des;
    }
    if (nxt < 0) {
        nxt = 0;
    }
    if (nxt > 32767) {
        nxt = 32767;
    }
    s_target_cm_s = (int16)nxt;
}

/* =====================================================================
 * 接口实现
 * ===================================================================== */
void speed_planner_init(void)
{
    uint8 i = 0;

    for (i = 0; i < (uint8)ROAD_HIST_N; i++) {
        s_hist[i] = ROAD_CLASS_NONE;
    }
    s_hist_idx = 0u;
    s_straight_cm = 0u;
    s_target_cm_s = 0;
    s_last_odom_cm = control_odom_cm();
}

void speed_planner_reset(void)
{
    uint8 i = 0;

    for (i = 0; i < (uint8)ROAD_HIST_N; i++) {
        s_hist[i] = ROAD_CLASS_NONE;
    }
    s_hist_idx = 0u;
    s_straight_cm = 0u;
    s_target_cm_s = 0;
    s_last_odom_cm = control_odom_cm();
}

void speed_planner_10ms(const TrackInfo_t *track)
{
    int32 odom = 0;
    int32 delta_cm = 0;
    int16 err = 0;
    int32 abs_err = 0;
    uint8 spd_ix = SPD_IX_CURVE1;
    uint8 has_ix = 0u;
    uint8 road_cls = ROAD_CLASS_CURVE;
    uint8 has_long = 0u;
    uint16 desired = 0u;
    int32 desired_i = 0;
    uint8 elem = (uint8)ELEM_NONE;

    odom = control_odom_cm();
    delta_cm = odom - s_last_odom_cm;
    if (delta_cm < 0) {
        delta_cm = 0;
    }
    s_last_odom_cm = odom;

    /* ---------- 无效帧/丢图：目标降速到 0，由 stop_mgr 兜底停车 ---------- */
    if ((track == 0) || (track->valid == 0u) || (track->img_stale != 0u)) {
        hist_push(ROAD_CLASS_NONE);
        target_ramp(0);
        return;
    }

    has_long = hist_has_long_straight();
    elem = track->elem;

    /* ---------- 显式优先级链：元素→速度档 ---------- */
    switch (elem) {
    case ELEM_JOLT:
        spd_ix = SPD_IX_JOLT;
        has_ix = 1u;
        road_cls = ROAD_CLASS_ELEMENT;
        break;
    case ELEM_STARTLINE:
        spd_ix = SPD_IX_FINAL;
        has_ix = 1u;
        road_cls = ROAD_CLASS_ELEMENT;
        break;
    case ELEM_RING:
        spd_ix = SPD_IX_RING;
        has_ix = 1u;
        road_cls = ROAD_CLASS_ELEMENT;
        break;
    case ELEM_RAMP:
        spd_ix = SPD_IX_RAMP;
        has_ix = 1u;
        road_cls = ROAD_CLASS_ELEMENT;
        break;
    case ELEM_OBS:
        spd_ix = SPD_IX_OBS;
        has_ix = 1u;
        road_cls = ROAD_CLASS_ELEMENT;
        break;
    case ELEM_CROSS:
        spd_ix = SPD_IX_CROSS;
        has_ix = 1u;
        road_cls = ROAD_CLASS_ELEMENT;
        break;
    default:
        has_ix = 0u;
        break;
    }

    if (has_ix == 0u) {
        /* ---------- 无元素：按误差/丢线分直道与弯道档 ---------- */
        err = planner_error(track);
        abs_err = (int32)ABS_I32((int32)err);
        if (abs_err < 0) {
            abs_err = -abs_err;
        }
        if ((abs_err <= (int32)g_param.straight_err_max)
            && (track->left_lost_cnt == 0u)
            && (track->right_lost_cnt == 0u)) {
            /* 直道：编码器里程门控判定超直/短直 */
            s_straight_cm += (uint32)delta_cm;
            if (s_straight_cm >= (uint32)g_param.history_gate_cm) {
                spd_ix = SPD_IX_MAX;
                road_cls = ROAD_CLASS_LONG;
            } else {
                spd_ix = SPD_IX_SHORT;
                road_cls = ROAD_CLASS_STRAIGHT;
            }
        } else if (abs_err >= (int32)g_param.curve_err_min) {
            spd_ix = SPD_IX_CURVE2;
            road_cls = ROAD_CLASS_CURVE;
            s_straight_cm = 0u;
        } else {
            spd_ix = SPD_IX_CURVE1;
            road_cls = ROAD_CLASS_CURVE;
            s_straight_cm = 0u;
        }
    } else {
        /* 元素态打断连续直道累计（历史队列仍保留长直标记用于预减速） */
        if (elem != ELEM_CROSS) {
            s_straight_cm = 0u;
        }
    }

    if (spd_ix >= (uint8)SPD_LVL_N) {
        spd_ix = (uint8)(SPD_LVL_N - 1);
    }
    desired_i = (int32)g_param.spd_lvl[spd_ix];

    /* ---------- 历史路型队列预减速（长直道后遇弯道/障碍额外减速） ---------- */
    if (has_long != 0u) {
        if ((spd_ix == SPD_IX_CURVE1) || (spd_ix == SPD_IX_CURVE2)
            || (spd_ix == SPD_IX_OBS)) {
            desired_i -= (int32)g_param.pre_decel_sub;
        }
    }
    if (desired_i < (int32)g_param.spd_min_cm_s) {
        desired_i = (int32)g_param.spd_min_cm_s;
    }
    if (desired_i < 0) {
        desired_i = 0;
    }
    if (desired_i > 32767) {
        desired_i = 32767;
    }
    desired = (uint16)desired_i;

    hist_push(road_cls);
    target_ramp((int16)desired);
}

int16 speed_planner_target_cm_s(void)
{
    return s_target_cm_s;
}
