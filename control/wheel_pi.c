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
 *     stall_tick_confirm（以 control_now_tick() 无符号差计时）→ 置标志并归零
 *   - 发车后延时 stall_enable_tick 才启用（control_now_tick() 差值），左右独立
 *   - 非运行态由 control_10ms 每 tick 调用 wheel_pi_reset()：积分持续清零
 *   - 速度/目标单位 cm/s，输出占空比（与 motor_drv 满量程 10000 对齐）
 *   - 目标速度由 outlet_targets() 限幅后传入，不再在 PI 内部拼 base±dv
 */

#include "control.h"
#include "control_internal.h"
#include "hal_config.h"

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
static uint32 s_arm_start_tick = 0u;
static uint8  s_arm_tick_valid = 0u;
static uint8  s_stall_l = 0u;
static uint8  s_stall_r = 0u;
static uint32 s_stall_start_l = 0u;
static uint32 s_stall_start_r = 0u;
static uint8  s_stall_seen_l = 0u;
static uint8  s_stall_seen_r = 0u;

/* =====================================================================
 * 内部：单轮 PI 计算
 * ===================================================================== */
static int16 wheel_pi_step(int16 target_cm_s, int16 meas_cm_s,
                           int16 kp_q8, int16 ki_q8,
                           int32 *integ,
                           uint32 *stall_start, uint8 *stall_seen,
                           uint8 *stall_flag,
                           uint32 now_tick, uint8 stall_enabled)
{
    int16 err = 0;
    int32 trial_int = 0;
    int32 raw = 0;
    int32 applied = 0;
    uint8 stall_cond = 0u;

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

    /* 堵转保护：发车延时后启用，按硬件 tick 无符号差确认持续时间 */
    if ((stall_enabled != 0u)
        && (ABS_I32(applied) > (int32)g_param.stall_out_thr)
        && (ABS_I32((int32)meas_cm_s) < (int32)g_param.stall_spd_thr)) {
        stall_cond = 1u;
    }
    if (stall_cond != 0u) {
        if (*stall_seen == 0u) {
            *stall_seen = 1u;
            *stall_start = now_tick;
        } else if ((uint32)(now_tick - *stall_start)
                   >= (uint32)g_param.stall_tick_confirm) {
            *stall_flag = 1u;
        }
    } else {
        *stall_seen = 0u;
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
    s_arm_start_tick = 0u;
    s_arm_tick_valid = 0u;
    s_stall_l = 0u;
    s_stall_r = 0u;
    s_stall_start_l = 0u;
    s_stall_start_r = 0u;
    s_stall_seen_l = 0u;
    s_stall_seen_r = 0u;
}

void wheel_pi_10ms(int16 tgt_l_cm_s, int16 tgt_r_cm_s,
                   int16 enc_l, int16 enc_r)
{
    uint32 now_tick = 0u;
    uint32 run_ticks = 0u;
    uint8  stall_enabled = 0u;
    int16  kp_r = 0;
    int16  ki_r = 0;

    now_tick = control_now_tick();
    if (s_arm_tick_valid == 0u) {
        s_arm_tick_valid = 1u;
        s_arm_start_tick = now_tick;
    }
    run_ticks = (uint32)(now_tick - s_arm_start_tick);
    /* 非动力模式（CAMERA/OBSERVE/ENCODER/SERVO）电机恒锁零，禁用堵转判定，
     * 避免锁定电机被误判为堵转；PI 仍可计算假设输出供观察。 */
#if (TEST_MODE_POWERED != 0)
    stall_enabled = (run_ticks >= (uint32)g_param.stall_enable_tick) ? 1u : 0u;
#else
    stall_enabled = 0u;
    (void)run_ticks;
#endif

    /* 编码器反馈 → 实测速度（cm/s） */
    s_meas_l = enc_to_cm_s(enc_l, g_param.enc_pulse_per_cm);
    s_meas_r = enc_to_cm_s(enc_r, g_param.enc_pulse_per_cm);

    /* 右轮 Kp/Ki 独立补偿（机械/电气差异） */
    kp_r = (int16)(g_param.wheel_kp + g_param.wheel_kp_adj_r);
    ki_r = (int16)(g_param.wheel_ki + g_param.wheel_ki_adj_r);

    s_out_l = wheel_pi_step(tgt_l_cm_s, s_meas_l, g_param.wheel_kp, g_param.wheel_ki,
                            &s_int_l, &s_stall_start_l, &s_stall_seen_l,
                            &s_stall_l, now_tick, stall_enabled);
    s_out_r = wheel_pi_step(tgt_r_cm_s, s_meas_r, kp_r, ki_r,
                            &s_int_r, &s_stall_start_r, &s_stall_seen_r,
                            &s_stall_r, now_tick, stall_enabled);
}

int16 wheel_pi_out_l(void)
{
    return s_out_l;
}

int16 wheel_pi_out_r(void)
{
    return s_out_r;
}

int16 wheel_pi_meas_l(void)
{
    return s_meas_l;
}

int16 wheel_pi_meas_r(void)
{
    return s_meas_r;
}

uint8 wheel_pi_stall_any(void)
{
    if ((s_stall_l != 0u) || (s_stall_r != 0u)) {
        return 1u;
    }
    return 0u;
}
