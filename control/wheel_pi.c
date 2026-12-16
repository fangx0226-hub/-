/**
 * @file    wheel_pi.c
 * @brief   L4 双轮独立速度 PI（真抗饱和 + 独立堵转保护 + 停车积分清零）
 * @layer   L4 control
 *
 * 继承 GND22 思想（AGENTS 一-11/一-13）：
 *   - 左右轮独立 PI：Kp/Ki 基础值 + 右轮独立增量补偿
 *   - 条件积分真抗饱和：仅当输出未饱和或误差有助于退出饱和时更新积分
 *   - 积分钳位 [wheel_int_min, wheel_int_max]；输出钳位 ±wheel_out_max
 *   - 死区 wheel_dead_zone；速度反馈只来自编码器（禁止拿占空比当速度）
 *   - 堵转保护：|输出|>stall_out_thr 且 |速度|<stall_spd_thr 持续
 *     stall_tick_confirm（1s 级）→ 置堵转标志并立即归零输出；
 *     发车后延时 stall_enable_tick（0.5s）才启用；左右轮独立判定
 *   - 非运行态由 control_10ms 每 tick 调用 wheel_pi_reset()：积分持续清零
 *   - 速度/目标单位 cm/s，输出占空比（与 motor_drv 满量程 10000 对齐）
 */

#include "control.h"
#include "control_internal.h"

/* 单位换算：10ms tick 内脉冲 → cm/s（cm/s = 脉冲 * 100 / 脉冲每 cm） */
#define TICK_PER_SEC_X100   100

/* =====================================================================
 * 内部状态
 * ===================================================================== */
static int32  s_int_l = 0;
static int32  s_int_r = 0;
static int16  s_out_l = 0;
static int16  s_out_r = 0;
static int16  s_meas_l = 0;
static int16  s_meas_r = 0;
static uint16 s_arm_ticks = 0u;
static uint8  s_stall_l = 0u;
static uint8  s_stall_r = 0u;
static uint16 s_stall_cnt_l = 0u;
static uint16 s_stall_cnt_r = 0u;

/* =====================================================================
 * 内部：单轮 PI 计算
 * ===================================================================== */
static int16 wheel_pi_step(int16 target_cm_s, int16 meas_cm_s,
                           int16 kp_q8, int16 ki_q8,
                           int32 *integ, uint16 *stall_cnt, uint8 *stall_flag)
{
    int16 err = 0;
    int32 trial_int = 0;
    int32 raw = 0;
    int32 applied = 0;

    /* 死区：|误差| ≤ wheel_dead_zone 视为 0 */
    err = (int16)(target_cm_s - meas_cm_s);
    if (ABS_I32((int32)err) <= (int32)g_param.wheel_dead_zone) {
        err = 0;
    }

    /* 积分试算（先乘后除 /256，Q8 Ki） */
    trial_int = *integ + ((int32)ki_q8 * (int32)err) / 256;
    if (trial_int > (int32)g_param.wheel_int_max) {
        trial_int = (int32)g_param.wheel_int_max;
    }
    if (trial_int < (int32)g_param.wheel_int_min) {
        trial_int = (int32)g_param.wheel_int_min;
    }

    /* P + I 输出（Q8 Kp） */
    raw = ((int32)kp_q8 * (int32)err) / 256 + trial_int;
    applied = raw;
    if (applied > (int32)g_param.wheel_out_max) {
        applied = (int32)g_param.wheel_out_max;
    }
    if (applied < -(int32)g_param.wheel_out_max) {
        applied = -(int32)g_param.wheel_out_max;
    }

    /* 真抗饱和：误差仍在推饱和方向时冻结积分 */
    if (((raw - applied) * (int32)err) <= 0) {
        *integ = trial_int;
    }

    /* 堵转保护：发车延时后启用，左右轮独立计数 */
    if ((s_arm_ticks >= g_param.stall_enable_tick)
        && (ABS_I32(applied) > (int32)g_param.stall_out_thr)
        && (ABS_I32((int32)meas_cm_s) < (int32)g_param.stall_spd_thr)) {
        if (*stall_cnt < 65535u) {
            (*stall_cnt)++;
        }
        if (*stall_cnt >= g_param.stall_tick_confirm) {
            *stall_flag = 1u;
        }
    } else {
        *stall_cnt = 0u;
    }

    if (*stall_flag != 0u) {
        applied = 0;
    }
    if (applied > 32767) {
        applied = 32767;
    }
    if (applied < -32767) {
        applied = -32767;
    }
    return (int16)applied;
}

/* 编码器增量 → 速度 cm/s（实车轮径/线数标定后由 enc_pulse_per_cm 表达） */
static int16 enc_to_cm_s(int16 enc, uint16 ppc)
{
    int32 spd = 0;

    if (ppc == 0u) {
        ppc = 1u;
    }
    spd = ((int32)enc * TICK_PER_SEC_X100) / (int32)ppc;
    if (spd > 32767) {
        spd = 32767;
    }
    if (spd < -32767) {
        spd = -32767;
    }
    return (int16)spd;
}

/* =====================================================================
 * 接口实现
 * ===================================================================== */
void wheel_pi_init(void)
{
    wheel_pi_reset();
}

void wheel_pi_reset(void)
{
    s_int_l = 0;
    s_int_r = 0;
    s_out_l = 0;
    s_out_r = 0;
    s_meas_l = 0;
    s_meas_r = 0;
    s_arm_ticks = 0u;
    s_stall_l = 0u;
    s_stall_r = 0u;
    s_stall_cnt_l = 0u;
    s_stall_cnt_r = 0u;
}

void wheel_pi_10ms(int16 enc_l, int16 enc_r)
{
    int16 base_spd = 0;
    int16 dv = 0;
    int16 tgt_l = 0;
    int16 tgt_r = 0;
    int16 kp_r = 0;
    int16 ki_r = 0;
    int32 tmp = 0;

    /* 编码器反馈 → 实测速度（cm/s） */
    s_meas_l = enc_to_cm_s(enc_l, g_param.enc_pulse_per_cm);
    s_meas_r = enc_to_cm_s(enc_r, g_param.enc_pulse_per_cm);

    if (s_arm_ticks < 65535u) {
        s_arm_ticks++;
    }

    /* 外环目标：V_L = base + Δv ; V_R = base - Δv */
    base_spd = speed_planner_target_cm_s();
    dv = diff_ctrl_dv_cm_s();
    tmp = (int32)base_spd + (int32)dv;
    if (tmp < 0) {
        tmp = 0;
    }
    if (tmp > 32767) {
        tmp = 32767;
    }
    tgt_l = (int16)tmp;
    tmp = (int32)base_spd - (int32)dv;
    if (tmp < 0) {
        tmp = 0;
    }
    if (tmp > 32767) {
        tmp = 32767;
    }
    tgt_r = (int16)tmp;

    /* 右轮 Kp/Ki 独立补偿（机械/电气差异） */
    kp_r = (int16)(g_param.wheel_kp + g_param.wheel_kp_adj_r);
    ki_r = (int16)(g_param.wheel_ki + g_param.wheel_ki_adj_r);

    s_out_l = wheel_pi_step(tgt_l, s_meas_l, g_param.wheel_kp, g_param.wheel_ki,
                            &s_int_l, &s_stall_cnt_l, &s_stall_l);
    s_out_r = wheel_pi_step(tgt_r, s_meas_r, kp_r, ki_r,
                            &s_int_r, &s_stall_cnt_r, &s_stall_r);
}

int16 wheel_pi_out_l(void)
{
    return s_out_l;
}

int16 wheel_pi_out_r(void)
{
    return s_out_r;
}

uint8 wheel_pi_stall_any(void)
{
    if ((s_stall_l != 0u) || (s_stall_r != 0u)) {
        return 1u;
    }
    return 0u;
}
