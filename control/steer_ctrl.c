/**
 * @file    steer_ctrl.c
 * @brief   L4 转向控制（动态前瞻三输入 + 误差限幅链 + 定点变增益 PD）
 * @layer   L4 control
 *
 * 继承 GND22 思想（AGENTS 一-2/一-6）：
 *   - 动态前瞻三输入：速度查表(fore_table) + 误差二次偏移 + 元素覆盖
 *   - 误差全链条独立限幅：误差 ±steer_err_max、帧间差 ±steer_err_dmax、
 *     微分项 ±steer_err_ddmax（先限幅再定增益）
 *   - 误差生成：前瞻行 8 倍权重 + 下两行各 1 倍（等效轻滤波前瞻窗）
 *   - Kp 左右分离（steer_kp / steer_kp_right）补偿机械不对称
 *   - 微分项 2 帧加权 w0/w1 (/20) 定点整数；固定 10ms 节拍，无帧域漂移
 *   - 舵机脉宽输出限幅 + 每 tick 变化率限幅（机械保护，培训 5.1.3）
 *   - 符号约定（培训 5.1.1）：赛道中心偏右 → error 为正 → 舵机向右
 *
 * 全部定点整数（Q8 增益 /256），无 float。
 */

#include "control.h"
#include "control_internal.h"

#define STEER_SAMPLE_N   3u      /* 前瞻窗行数 */
#define STEER_D_WEIGHT_DEN 20    /* 0.8/0.2 → 16/4 /20（AGENTS 一-8） */

/* 误差生成权重：前瞻行 8 倍 + 下两行各 1 倍（GND22 思想） */
static const CODE uint8 s_sample_w[STEER_SAMPLE_N] = { 8u, 1u, 1u };

/* =====================================================================
 * 内部状态
 * ===================================================================== */
static int16  s_prev_e = 0;        /* 上一 tick 限幅后误差 */
static int16  s_prev_de = 0;       /* 上一 tick 限幅后误差差分 */
static int16  s_err_out = 0;       /* 当前限幅后误差（供差速/查询） */
static uint16 s_servo_us = 1500u;  /* 当前舵机脉宽（限幅/限速后） */
static uint8  s_have_prev = 0u;    /* 连续有效帧标志（恢复首帧 D=0） */

/* =====================================================================
 * 内部工具
 * ===================================================================== */
static uint8 clamp_row_u8(int16 row)
{
    if (row < (int16)ROW_FAR) {
        return (uint8)ROW_FAR;
    }
    if (row > (int16)ROW_NEAR) {
        return (uint8)ROW_NEAR;
    }
    return (uint8)row;
}

/* 前瞻窗误差：row 起三行按 8/1/1 加权；权重行全丢时回退最近有效中线 */
static uint8 sample_error(const TrackInfo_t *track, uint8 row, int16 *err_out)
{
    uint8 k = 0;
    uint8 r = 0;
    int32 sum = 0;
    int32 wsum = 0;
    int16 e = 0;

    if ((track == 0) || (err_out == 0)) {
        return 0u;
    }
    for (k = 0; k < (uint8)STEER_SAMPLE_N; k++) {
        r = (uint8)(row + k);
        if (r > (uint8)ROW_NEAR) {
            break;
        }
        if (track->midline[r] != LINE_LOST) {
            e = (int16)track->midline[r] - (int16)g_param.line_ref_col;
            sum += (int32)e * (int32)s_sample_w[k];
            wsum += (int32)s_sample_w[k];
        }
    }
    if (wsum > 0) {
        *err_out = (int16)(sum / wsum);
        return 1u;
    }
    /* 前瞻窗无效：向近端寻找第一条有效中线 */
    for (r = row; r <= (uint8)ROW_NEAR; r++) {
        if (track->midline[r] != LINE_LOST) {
            *err_out = (int16)track->midline[r] - (int16)g_param.line_ref_col;
            return 1u;
        }
    }
    return 0u;
}

/* 速度 → 前瞻查表索引（16 项线性映射，先乘后除） */
static uint8 foresight_base_row(int16 target_spd_cm_s)
{
    int32 spd = (int32)target_spd_cm_s;
    int32 max_spd = (int32)g_param.spd_lvl[SPD_IX_FINAL];
    uint32 idx = 0u;

    if (max_spd <= 0) {
        max_spd = 1;
    }
    if (spd < 0) {
        spd = 0;
    }
    if (spd > max_spd) {
        spd = max_spd;
    }
    idx = (uint32)((uint32)spd * (uint32)(FORE_TABLE_N - 1) / (uint32)max_spd);
    if (idx >= (uint32)FORE_TABLE_N) {
        idx = (uint32)(FORE_TABLE_N - 1);
    }
    return clamp_row_u8((int16)g_param.fore_table[idx]);
}

/* =====================================================================
 * 接口实现
 * ===================================================================== */
void steer_ctrl_init(void)
{
    s_prev_e = 0;
    s_prev_de = 0;
    s_err_out = 0;
    s_servo_us = g_param.servo_center_us;
    s_have_prev = 0u;
}

void steer_ctrl_reset(void)
{
    s_prev_e = 0;
    s_prev_de = 0;
    s_err_out = 0;
    s_servo_us = g_param.servo_center_us;
    s_have_prev = 0u;
}

void steer_ctrl_10ms(const TrackInfo_t *track)
{
    uint8 ok = 0u;
    uint8 base_row = 0u;
    uint8 fore_row = 0u;
    int16 e_raw = 0;
    int16 e = 0;
    int16 de = 0;
    int16 df = 0;
    int16 kp = 0;
    int32 p_term = 0;
    int32 d_term = 0;
    int32 target_us = 0;
    int32 last_us = 0;
    int32 delta_us = 0;
    int32 rate = 0;
    int32 abse = 0;
    int32 f_off = 0;
    int32 ref_sq = 0;

    if ((track == 0) || (track->valid == 0u) || (track->img_stale != 0u)) {
        ok = 0u;
    } else {
        /* ---------- 1. 动态前瞻三输入：速度查表 + 元素覆盖 ---------- */
        if (track->elem == (uint8)ELEM_OBS) {
            base_row = clamp_row_u8((int16)g_param.fore_obs_row);
        } else if (track->elem == (uint8)ELEM_RAMP) {
            base_row = clamp_row_u8((int16)g_param.fore_ramp_row);
        } else if (track->elem == (uint8)ELEM_RING) {
            base_row = clamp_row_u8((int16)g_param.fore_ring_row);
        } else {
            base_row = foresight_base_row(speed_planner_target_cm_s());
        }

        /* 第一次采样：得到误差 */
        ok = sample_error(track, base_row, &e_raw);
        if (ok != 0u) {
            /* 误差二次偏移：offset = fore_err_offset * e² / ref_col² */
            abse = (int32)ABS_I32((int32)e_raw);
            if (abse > (int32)g_param.steer_err_max) {
                abse = (int32)g_param.steer_err_max;
            }
            ref_sq = (int32)g_param.line_ref_col * (int32)g_param.line_ref_col;
            if (ref_sq <= 0) {
                ref_sq = 1;
            }
            f_off = ((int32)g_param.fore_err_offset * abse * abse) / ref_sq;
            fore_row = clamp_row_u8((int16)base_row + (int16)f_off);
            /* 二次采样：用实际前瞻行误差 */
            if (fore_row != base_row) {
                if (sample_error(track, fore_row, &e) == 0u) {
                    e = e_raw;
                }
            } else {
                e = e_raw;
            }
        }
    }

    if (ok == 0u) {
        /* 无效帧：误差清零，D 历史重置（恢复首帧无微分冲击） */
        e = 0;
        s_prev_e = 0;
        s_prev_de = 0;
        s_have_prev = 0u;
        s_err_out = 0;
    } else {
        /* ---------- 2. 误差全链条独立限幅 ---------- */
        if (e > g_param.steer_err_max) {
            e = g_param.steer_err_max;
        }
        if (e < -g_param.steer_err_max) {
            e = -g_param.steer_err_max;
        }
        if (s_have_prev == 0u) {
            de = 0;                 /* 首帧/恢复首帧：D=0 */
        } else {
            de = (int16)(e - s_prev_e);
        }
        if (de > g_param.steer_err_dmax) {
            de = g_param.steer_err_dmax;
        }
        if (de < -g_param.steer_err_dmax) {
            de = -g_param.steer_err_dmax;
        }

        /* 微分项 2 帧加权 (w0*de + w1*prev_de)/20，再独立限幅 */
        df = (int16)(((int32)g_param.servo_d_w0 * (int32)de
                    + (int32)g_param.servo_d_w1 * (int32)s_prev_de)
                    / STEER_D_WEIGHT_DEN);
        if (df > g_param.steer_err_ddmax) {
            df = g_param.steer_err_ddmax;
        }
        if (df < -g_param.steer_err_ddmax) {
            df = -g_param.steer_err_ddmax;
        }

        /* ---------- 3. 定点变增益 PD（左右 Kp 分离） ---------- */
        if (e >= 0) {
            kp = g_param.steer_kp_right;
        } else {
            kp = g_param.steer_kp;
        }
        p_term = ((int32)kp * (int32)e) / 256;
        d_term = ((int32)g_param.steer_kd * (int32)df) / 256;

        s_prev_e = e;
        s_prev_de = de;
        s_have_prev = 1u;
        s_err_out = e;
    }

    /* 无效帧路径：P/D 项均为 0（目标回中位） */
    if (ok == 0u) {
        p_term = 0;
        d_term = 0;
    }

    /* ---------- 4. 舵机脉宽限幅 + 变化率限幅 ---------- */
    target_us = (int32)g_param.servo_center_us + p_term + d_term;
    if (target_us < (int32)g_param.servo_min_us) {
        target_us = (int32)g_param.servo_min_us;
    }
    if (target_us > (int32)g_param.servo_max_us) {
        target_us = (int32)g_param.servo_max_us;
    }
    last_us = (int32)s_servo_us;
    delta_us = target_us - last_us;
    rate = (int32)g_param.steer_rate_us_per_tick;
    if (rate <= 0) {
        rate = 0;
    }
    if (rate > 0) {
        if (delta_us > rate) {
            delta_us = rate;
        }
        if (delta_us < -rate) {
            delta_us = -rate;
        }
        target_us = last_us + delta_us;
    }
    s_servo_us = (uint16)target_us;
}

int16 steer_ctrl_error(void)
{
    return s_err_out;
}

uint16 steer_ctrl_servo_us(void)
{
    return s_servo_us;
}
