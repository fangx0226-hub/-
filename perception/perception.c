/**
 * @file    perception.c
 * @brief   L3 感知层编排（位图 → 搜线 → 元素状态机 → TrackInfo 发布）
 * @layer   L3 perception
 *
 * 职责（perception.h 契约）：
 *   - 帧域入口 perception_frame_process：取 vision 最新位图 → findline →
 *     5 个元素状态机推进（enter/confirm/exit/timeout）→ 汇总主元素 →
 *     发布 TrackInfo（valid/img_stale/elem/elem_conf/边线/中线/前瞻行）
 *   - 10ms 域入口 perception_10ms：帧龄超龄置 img_stale（丢图保护）
 *   - IMU 输入 perception_input_imu：由调度层 10ms 域注入（L3 不直接调 hal）
 *   - 状态复位统一 perception_reset → 各子模块 xxx_reset()
 */

#include "perception_internal.h"
#include "vision.h"

/* =====================================================================
 * 内部实例
 * ===================================================================== */
static XDATA TrackInfo_t s_track;      /* 对上层只读发布 */
PerceptionCtx_t g_pctx;

/* 帧龄检测（10ms 域）：基于硬件 tick 的无符号差值 */
static uint32 s_age_frame_id = 0u;
static uint32 s_age_last_tick = 0u;
static uint8  s_age_inited = 0u;

/* =====================================================================
 * 内部小工具
 * ===================================================================== */
static uint8 u8_clamp_row(int16 row)
{
    if (row < (int16)ROW_FAR) {
        return (uint8)ROW_FAR;
    }
    if (row > (int16)ROW_NEAR) {
        return (uint8)ROW_NEAR;
    }
    return (uint8)row;
}

static uint8 u8_clamp_u8(uint16 v, uint8 lo, uint8 hi)
{
    if (v < (uint16)lo) {
        return lo;
    }
    if (v > (uint16)hi) {
        return hi;
    }
    return (uint8)v;
}

uint16 perception_tick_delta(uint32 *last_tick)
{
    uint32 now = g_pctx.tick;
    uint32 diff = 0;

    if (last_tick == 0) {
        return 0u;
    }
    diff = now - *last_tick;
    *last_tick = now;
    if (diff > 65535u) {
        return 65535u;
    }
    return (uint16)diff;
}

void elem_sm_tick(elem_sm_t *sm, uint32 *last_tick)
{
    uint16 dt = 0;
    uint32 sum = 0;

    if (sm == 0) {
        return;
    }
    dt = perception_tick_delta(last_tick);
    sum = (uint32)sm->tick_cnt + (uint32)dt;
    if (sum > 65535u) {
        sm->tick_cnt = 65535u;
    } else {
        sm->tick_cnt = (uint16)sum;
    }
}

/* 清空 TrackInfo 到安全初始态 */
static void track_clear(void)
{
    uint8 i = 0;

    s_track.frame_id = 0u;
    s_track.valid = 0u;
    s_track.img_stale = 1u;
    s_track.elem = (uint8)ELEM_NONE;
    s_track.elem_conf = 0u;
    s_track.foresight_row = (uint8)ROW_NEAR;
    s_track.top_row = (uint8)ROW_NEAR;
    s_track.left_lost_cnt = 0u;
    s_track.right_lost_cnt = 0u;
    for (i = 0; i < (uint8)IMG_H; i++) {
        s_track.leftline[i] = LINE_LOST;
        s_track.rightline[i] = LINE_LOST;
        s_track.midline[i] = LINE_LOST;
    }
}

/* 元素主优先级链：起跑线 > 环岛 > 坡道 > 障碍 > 十字 */
static void publish_element(void)
{
    uint8 elem = (uint8)ELEM_NONE;
    uint8 conf = 0u;

    if (element_startline_active() != 0u) {
        elem = (uint8)ELEM_STARTLINE;
        conf = 100u;
    } else if (element_ring_active() != 0u) {
        elem = (uint8)ELEM_RING;
        conf = 90u;
    } else if (element_ramp_active() != 0u) {
        elem = (uint8)ELEM_RAMP;
        conf = 85u;
    } else if (element_obs_active() != 0u) {
        elem = (uint8)ELEM_OBS;
        conf = 80u;
    } else if (element_cross_active() != 0u) {
        elem = (uint8)ELEM_CROSS;
        conf = 75u;
    }

    s_track.elem = elem;
    s_track.elem_conf = conf;
}

/* =====================================================================
 * 接口实现
 * ===================================================================== */
void perception_init(void)
{
    g_pctx.track = &s_track;
    g_pctx.odom_cm = 0;
    g_pctx.tick = 0u;
    g_pctx.imu_gyro_y = 0;
    g_pctx.last_frame_id = 0u;
    g_pctx.last_tick = 0u;
    g_pctx.has_last_frame = 0u;
    g_pctx.feat.max_width_ratio_pct = 0u;
    g_pctx.feat.near_width_ratio_pct = 0u;
    g_pctx.feat.near_valid_rows = 0u;
    g_pctx.feat.mid_valid_rows = 0u;
    g_pctx.feat.wide_row_cnt = 0u;
    g_pctx.feat.narrow_row_cnt = 0u;
    g_pctx.feat.edge_jump_px = 0u;
    g_pctx.feat.start_jump_cnt = 0u;
    g_pctx.feat.lost_left_near = 0u;
    g_pctx.feat.lost_right_near = 0u;
    g_pctx.feat.strong_side = 0u;
    g_pctx.feat.raw_wide_seen = 0u;

    track_clear();
    s_age_frame_id = 0u;
    s_age_last_tick = 0u;
    s_age_inited = 0u;

    findline_reset();
    element_cross_reset();
    element_ring_reset();
    element_ramp_reset();
    element_obs_reset();
    element_startline_reset();
}

void perception_reset(void)
{
    g_pctx.odom_cm = 0;
    g_pctx.tick = 0u;
    g_pctx.imu_gyro_y = 0;
    g_pctx.last_frame_id = 0u;
    g_pctx.last_tick = 0u;
    g_pctx.has_last_frame = 0u;

    track_clear();
    s_age_frame_id = 0u;
    s_age_last_tick = 0u;
    s_age_inited = 0u;

    findline_reset();
    element_cross_reset();
    element_ring_reset();
    element_ramp_reset();
    element_obs_reset();
    element_startline_reset();
}

void perception_input_imu(int16 gyro_y)
{
    g_pctx.imu_gyro_y = gyro_y;
}

void perception_10ms(uint32 sys_tick_10ms)
{
    uint32 fid = s_track.frame_id;
    uint32 age = 0u;

    if (s_age_inited == 0u) {
        s_age_inited = 1u;
        s_age_frame_id = fid;
        s_age_last_tick = sys_tick_10ms;
        return;
    }
    if (fid != s_age_frame_id) {
        /* 新帧已到：帧龄清零 */
        s_age_frame_id = fid;
        s_age_last_tick = sys_tick_10ms;
        s_track.img_stale = 0u;
        return;
    }
    /* 无符号差值：与 10ms 硬件 tick 回绕安全，不依赖调用次数 */
    age = (uint32)(sys_tick_10ms - s_age_last_tick);
    if (age >= (uint32)g_param.stale_max_tick) {
        s_track.img_stale = 1u;
    }
}

uint8 perception_frame_process(int32 odom_dist_cm, uint32 sys_tick_10ms)
{
    const uint8 *bitmap = 0;
    uint32 frame_id = 0u;

    g_pctx.track = &s_track;
    g_pctx.odom_cm = odom_dist_cm;
    g_pctx.tick = sys_tick_10ms;

    if (vision_get_frame(&bitmap, &frame_id) == 0u) {
        return 0u;      /* 无新帧：保持上一帧 TrackInfo，由 10ms 域判帧龄 */
    }

    /* 新帧发布：先清逐帧状态 */
    s_track.frame_id = frame_id;
    s_track.img_stale = 0u;
    s_track.valid = 0u;
    s_track.elem = (uint8)ELEM_NONE;
    s_track.elem_conf = 0u;
    s_track.foresight_row = u8_clamp_row((int16)g_param.line_foresight_row);

    g_pctx.last_frame_id = frame_id;
    g_pctx.last_tick = sys_tick_10ms;
    g_pctx.has_last_frame = 1u;
    s_age_frame_id = frame_id;
    s_age_last_tick = sys_tick_10ms;

    /* 1. 基础搜线 + 特征量化 + 多帧斜率补线 */
    findline_process(bitmap);

    /* 2. 元素状态机推进（每个元素：进入候选→多帧确认→反向校验退出→兜底超时） */
    (void)element_startline_enter();
    (void)element_startline_confirm();
    (void)element_startline_exit();
    element_startline_timeout();

    (void)element_ring_enter();
    (void)element_ring_confirm();
    (void)element_ring_exit();
    element_ring_timeout();

    (void)element_ramp_enter();
    (void)element_ramp_confirm();
    (void)element_ramp_exit();
    element_ramp_timeout();

    (void)element_obs_enter();
    (void)element_obs_confirm();
    (void)element_obs_exit();
    element_obs_timeout();

    (void)element_cross_enter();
    (void)element_cross_confirm();
    (void)element_cross_exit();
    element_cross_timeout();

    /* 3. 汇总主元素与置信度 */
    publish_element();

    /* 4. 前瞻行建议（控制层可按速度/元素二次覆盖） */
    s_track.foresight_row = u8_clamp_u8((uint16)g_param.line_foresight_row,
                                        (uint8)ROW_FAR, (uint8)ROW_NEAR);

    return 1u;
}

const TrackInfo_t *perception_track(void)
{
    return &s_track;
}
