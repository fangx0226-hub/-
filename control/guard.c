/**
 * @file    guard.c
 * @brief   L4 轻量保护层实现（对应设计文档 §5.1）
 * @layer   L4 control
 *
 * 四类保护：
 *   1. 图像新鲜度：frame_id 不变化达 stale_max_tick → hold（VISION_STALE）；
 *   2. 中线滞回：无有效中线达 line_hold_tick → hold（LINE_LOST），
 *      连续 line_recover_frames 个真实新帧有效才解除；
 *      运行态累计达 lost_stop_tick → stop_latched 锁存停车；
 *   3. 单路编码器停更：输出高 + 本周期增量 0 + 另一轮在动，持续
 *      enc_stale_confirm_tick → 硬故障 ENC_L_STALE/ENC_R_STALE；
 *   4. 发车门控 guard_arm_ok()：帧新鲜、中线有效且恢复帧数达标、无锁存。
 */

#include "guard.h"

/* =====================================================================
 * 内部状态
 * ===================================================================== */
typedef struct {
    uint32 last_frame_id;
    uint32 last_frame_tick;
    uint32 last_line_ok_tick;
    uint32 enc_start_l;
    uint32 enc_start_r;
    uint8  enc_seen_l;
    uint8  enc_seen_r;
    uint8  line_good_frames;
    uint8  frame_seen;
    uint8  inited;
    uint8  hold;
    uint8  fault;
    uint8  stop_latched;
    uint8  reason;
} GuardCtx_t;

static GuardCtx_t s_g;

static void guard_clear_state(void)
{
    s_g.last_frame_id = 0u;
    s_g.last_frame_tick = 0u;
    s_g.last_line_ok_tick = 0u;
    s_g.enc_start_l = 0u;
    s_g.enc_start_r = 0u;
    s_g.enc_seen_l = 0u;
    s_g.enc_seen_r = 0u;
    s_g.line_good_frames = 0u;
    s_g.frame_seen = 0u;
    s_g.inited = 0u;
    s_g.hold = 0u;
    s_g.fault = 0u;
    s_g.stop_latched = 0u;
    s_g.reason = (uint8)STOP_REASON_NONE;
}

/* =====================================================================
 * 接口实现
 * ===================================================================== */
void guard_init(void)
{
    guard_clear_state();
}

void guard_reset(void)
{
    guard_clear_state();
}

void guard_10ms(uint32 now_tick, const TrackInfo_t *track,
                int16 enc_l_delta, int16 enc_r_delta,
                int16 meas_l_cm_s, int16 meas_r_cm_s,
                int16 duty_l, int16 duty_r,
                uint8 running, uint32 run_ticks)
{
    uint8 new_frame = 0u;
    uint32 age = 0u;
    uint16 confirm = 0u;

    if (s_g.inited == 0u) {
        s_g.inited = 1u;
        if (track != 0) {
            s_g.last_frame_id = track->frame_id;
            if (track->frame_id != 0u) {
                s_g.frame_seen = 1u;
            }
        }
        s_g.last_frame_tick = now_tick;
        s_g.last_line_ok_tick = now_tick;
        s_g.line_good_frames = 0u;
    }

    /* 1. 只有 frame_id 变化才算新帧；恢复计数只在新帧上增加 */
    if ((track != 0) && (track->frame_id != s_g.last_frame_id)) {
        s_g.last_frame_id = track->frame_id;
        s_g.last_frame_tick = now_tick;
        s_g.frame_seen = 1u;
        new_frame = 1u;
    }

    /* 中线有效性只在真实新帧上更新：禁止重复 tick 刷新有效时刻/恢复计数 */
    if ((new_frame != 0u) && (track != 0)) {
        if ((track->valid != 0u) && (track->img_stale == 0u)) {
            s_g.last_line_ok_tick = now_tick;
            if (s_g.line_good_frames < 255u) {
                s_g.line_good_frames++;
            }
        } else {
            s_g.line_good_frames = 0u;
        }
    }

    /* 2. 图像源超时 → hold（VISION_STALE） */
    age = (uint32)(now_tick - s_g.last_frame_tick);
    if ((s_g.frame_seen == 0u)
        || (age >= (uint32)g_param.stale_max_tick)) {
        s_g.hold = 1u;
        s_g.reason = (uint8)STOP_REASON_VISION_STALE;
        /* 图像断流恢复后同样需连续新帧重新确认中线 */
        s_g.line_good_frames = 0u;
    } else {
        /* 3. 中线滞回：无有效线达 line_hold_tick → hold（LINE_LOST） */
        age = (uint32)(now_tick - s_g.last_line_ok_tick);
        if (age >= (uint32)g_param.line_hold_tick) {
            s_g.hold = 1u;
            if (s_g.reason != (uint8)STOP_REASON_VISION_STALE) {
                s_g.reason = (uint8)STOP_REASON_LINE_LOST;
            }
        } else if ((s_g.hold != 0u) && (s_g.fault == 0u)
                   && (s_g.line_good_frames >= g_param.line_recover_frames)) {
            s_g.hold = 0u;
            s_g.reason = (uint8)STOP_REASON_NONE;
        }
    }

    /* 4. 丢线/停帧超时 → 锁存停车（无符号 tick 差，运行态有效） */
    if ((running != 0u)
        && ((uint32)(now_tick - s_g.last_line_ok_tick)
            >= (uint32)g_param.lost_stop_tick)) {
        s_g.hold = 1u;
        s_g.stop_latched = 1u;
        if ((s_g.reason != (uint8)STOP_REASON_VISION_STALE)
            && (s_g.reason != (uint8)STOP_REASON_LINE_LOST)) {
            s_g.reason = (uint8)STOP_REASON_LINE_LOST;
        }
    }

    /* 非运行态且线恢复后清除停车锁存，允许显式 KEY1 重新发车 */
    if ((running == 0u) && (s_g.hold == 0u) && (s_g.fault == 0u)) {
        s_g.stop_latched = 0u;
    }

    /* 5. 单路编码器停更：输出高 + 本周期增量 0 + 另一轮在动，
     *    持续时间用硬件 tick 无符号差值确认 */
    confirm = g_param.enc_stale_confirm_tick;
    if (confirm == 0u) {
        confirm = 1u;
    }
    if ((running != 0u)
        && (run_ticks >= (uint32)g_param.stall_enable_tick)) {
        if ((ABS_I32((int32)duty_l) > (int32)g_param.stall_out_thr)
            && (enc_l_delta == 0)
            && (ABS_I32((int32)meas_r_cm_s) > (int32)g_param.stall_spd_thr)) {
            if (s_g.enc_seen_l == 0u) {
                s_g.enc_seen_l = 1u;
                s_g.enc_start_l = now_tick;
            } else if ((uint32)(now_tick - s_g.enc_start_l)
                       >= (uint32)confirm) {
                s_g.hold = 1u;
                s_g.fault = 1u;
                s_g.reason = (uint8)STOP_REASON_ENC_L_STALE;
            }
        } else {
            s_g.enc_seen_l = 0u;
        }
        if ((ABS_I32((int32)duty_r) > (int32)g_param.stall_out_thr)
            && (enc_r_delta == 0)
            && (ABS_I32((int32)meas_l_cm_s) > (int32)g_param.stall_spd_thr)) {
            if (s_g.enc_seen_r == 0u) {
                s_g.enc_seen_r = 1u;
                s_g.enc_start_r = now_tick;
            } else if ((uint32)(now_tick - s_g.enc_start_r)
                       >= (uint32)confirm) {
                s_g.hold = 1u;
                s_g.fault = 1u;
                if (s_g.reason != (uint8)STOP_REASON_ENC_L_STALE) {
                    s_g.reason = (uint8)STOP_REASON_ENC_R_STALE;
                }
            }
        } else {
            s_g.enc_seen_r = 0u;
        }
    } else {
        s_g.enc_seen_l = 0u;
        s_g.enc_seen_r = 0u;
    }
}

uint8 guard_hold(void)
{
    return s_g.hold;
}

uint8 guard_fault(void)
{
    return s_g.fault;
}

uint8 guard_stop_latched(void)
{
    return s_g.stop_latched;
}

uint8 guard_reason(void)
{
    return s_g.reason;
}

uint8 guard_arm_ok(uint32 now_tick, const TrackInfo_t *track)
{
    if ((s_g.fault != 0u) || (s_g.hold != 0u)
        || (s_g.stop_latched != 0u) || (s_g.frame_seen == 0u)) {
        return 0u;
    }
    if (track == 0) {
        return 0u;
    }
    if ((track->valid == 0u) || (track->img_stale != 0u)) {
        return 0u;
    }
    if ((uint32)(now_tick - s_g.last_frame_tick)
        >= (uint32)g_param.stale_max_tick) {
        return 0u;
    }
    if (s_g.line_good_frames < g_param.line_recover_frames) {
        return 0u;
    }
    return 1u;
}

void guard_clear_fault(void)
{
    s_g.fault = 0u;
    s_g.hold = 0u;
    s_g.stop_latched = 0u;
    s_g.enc_seen_l = 0u;
    s_g.enc_seen_r = 0u;
    s_g.reason = (uint8)STOP_REASON_NONE;
    /* 保留 last_frame_tick / line_good_frames，继续要求新鲜帧与恢复帧数 */
}
