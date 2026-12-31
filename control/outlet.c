/**
 * @file    outlet.c
 * @brief   L4 唯一出口实现（目标限幅 + 物理输出限幅 + 同 tick 堵转 + 看门狗）
 * @layer   L4 control
 *
 * 对应设计文档 §5.2：
 *   - outlet_targets(): 限幅 base/dv 与左右轮目标到 outlet_vmax_cm_s；
 *   - outlet_publish(): 限幅 duty/servo，同 tick 检查 wheel_pi_stall_any() 归零两轮；
 *   - outlet_watchdog_isr(): 由 10ms 定时器 ISR 调用，主循环心跳丢失达
 *     outlet_lease_tick 则调用 ISR 安全的 motor_emergency_zero()；
 *   - s_wdog_trip 只允许 outlet_clear_fault()（stop_mgr KEY3 复位路径）清除，
 *     outlet_force_zero()/outlet_reset() 不得清除。
 */

#include "outlet.h"
#include "control.h"
#include "control_internal.h"
#include "hal_drivers.h"

/* =====================================================================
 * 内部状态
 * ===================================================================== */
static uint8  s_target_flags = 0u;
static int16  s_pub_base = 0;
static int16  s_pub_dv = 0;
static int16  s_pub_tgt_l = 0;
static int16  s_pub_tgt_r = 0;
static int16  s_prev_duty_l = 0;
static int16  s_prev_duty_r = 0;

/* 心跳计数/租约状态：16 位避免 32 位读写撕裂 */
static volatile uint16 s_hb = 0u;
static volatile uint16 s_seen_hb = 0u;
static volatile uint16 s_miss_cnt = 0u;
static volatile uint8  s_lease_armed = 0u;
static volatile uint8  s_wdog_trip = 0u;

/* =====================================================================
 * 接口实现
 * ===================================================================== */
void outlet_init(void)
{
    s_wdog_trip = 0u;       /* 上电初始化：仅此处清零故障锁存 */
    outlet_reset();
}

void outlet_reset(void)
{
    s_target_flags = 0u;
    s_pub_base = 0;
    s_pub_dv = 0;
    s_pub_tgt_l = 0;
    s_pub_tgt_r = 0;
    s_prev_duty_l = 0;
    s_prev_duty_r = 0;
    s_hb = 0u;
    s_seen_hb = 0u;
    s_miss_cnt = 0u;
    s_lease_armed = 0u;
    /* 注意：不得清除 s_wdog_trip（仅显式复位 KEY3 路径可清） */
}

uint8 outlet_targets(const OutletIn_t *in, int16 *tgt_l, int16 *tgt_r)
{
    int32 vmax = 0;
    int32 dvmax = 0;
    int32 base = 0;
    int32 dv = 0;
    int32 tl = 0;
    int32 tr = 0;
    uint8 flags = 0u;

    if ((in == 0) || (in->allow == 0u)) {
        s_pub_base = 0;
        s_pub_dv = 0;
        s_pub_tgt_l = 0;
        s_pub_tgt_r = 0;
        s_target_flags = OUTLET_CLAMP_ZERO;
        if (tgt_l != 0) {
            *tgt_l = 0;
        }
        if (tgt_r != 0) {
            *tgt_r = 0;
        }
        return OUTLET_CLAMP_ZERO;
    }

    vmax = (int32)g_param.outlet_vmax_cm_s;
    dvmax = (int32)g_param.diff_dv_max;
    if (dvmax < 0) {
        dvmax = 0;
    }
    base = (int32)in->base_req;
    dv = (int32)in->dv_req;

    if (base < 0) {
        base = 0;
        flags |= OUTLET_CLAMP_SPEED;
    }
    if (base > vmax) {
        base = vmax;
        flags |= OUTLET_CLAMP_SPEED;
    }
    if (dv > dvmax) {
        dv = dvmax;
        flags |= OUTLET_CLAMP_DV;
    }
    if (dv < -dvmax) {
        dv = -dvmax;
        flags |= OUTLET_CLAMP_DV;
    }

    tl = base + dv;
    tr = base - dv;
    if (tl > vmax) {
        tl = vmax;
        flags |= OUTLET_CLAMP_SPEED;
    }
    if (tl < 0) {
        tl = 0;
        flags |= OUTLET_CLAMP_SPEED;
    }
    if (tr > vmax) {
        tr = vmax;
        flags |= OUTLET_CLAMP_SPEED;
    }
    if (tr < 0) {
        tr = 0;
        flags |= OUTLET_CLAMP_SPEED;
    }

    s_pub_base = (int16)base;
    s_pub_dv = (int16)dv;
    s_pub_tgt_l = (int16)tl;
    s_pub_tgt_r = (int16)tr;
    s_target_flags = flags;
    if (tgt_l != 0) {
        *tgt_l = (int16)tl;
    }
    if (tgt_r != 0) {
        *tgt_r = (int16)tr;
    }
    return flags;
}

void outlet_publish(const OutletIn_t *in, int16 duty_l, int16 duty_r,
                    uint32 now_tick, OutletOut_t *out)
{
    int32 dl = (int32)duty_l;
    int32 dr = (int32)duty_r;
    int32 maxd = (int32)g_param.wheel_out_max;
    uint16 center = g_param.servo_center_us;
    uint16 smin = g_param.servo_min_us;
    uint16 smax = g_param.servo_max_us;
    uint16 servo = center;
    uint8 allow = 0u;
    uint8 flags = 0u;

    if (in != 0) {
        allow = in->allow;
        servo = in->servo_req;
    }
    (void)now_tick;

    /* 每个 10ms 控制周期刷新心跳并武装租约；即使 allow=0 也说明主循环仍在运行 */
    s_hb++;
    s_lease_armed = 1u;

#if (TEST_MODE_POWERED != 0)
    if ((allow == 0u) || (wheel_pi_stall_any() != 0u) || (s_wdog_trip != 0u)) {
        if (wheel_pi_stall_any() != 0u) {
            stop_mgr_force_fault((uint8)STOP_REASON_STALL);
        }
        if (s_wdog_trip != 0u) {
            stop_mgr_force_fault((uint8)STOP_REASON_OUTLET_WDOG);
        }
        motor_stop_lock();
        servo_set_pulse(center);
        flags = OUTLET_CLAMP_ZERO;
        dl = 0;
        dr = 0;
        servo = center;
        s_prev_duty_l = 0;
        s_prev_duty_r = 0;
        wheel_pi_reset();
    } else {
        motor_unlock();     /* 全工程唯一解锁点（仅动力模式编译生成） */
        if (maxd < 0) {
            maxd = 0;
        }
        if (dl > maxd) {
            dl = maxd;
            flags |= OUTLET_CLAMP_DUTY;
        }
        if (dl < -maxd) {
            dl = -maxd;
            flags |= OUTLET_CLAMP_DUTY;
        }
        if (dr > maxd) {
            dr = maxd;
            flags |= OUTLET_CLAMP_DUTY;
        }
        if (dr < -maxd) {
            dr = -maxd;
            flags |= OUTLET_CLAMP_DUTY;
        }
        if (servo < smin) {
            servo = smin;
            flags |= OUTLET_CLAMP_SERVO;
        }
        if (servo > smax) {
            servo = smax;
            flags |= OUTLET_CLAMP_SERVO;
        }
        motor_set((int16)dl, (int16)dr);
        servo_set_pulse(servo);
        s_prev_duty_l = (int16)dl;
        s_prev_duty_r = (int16)dr;
    }
#else
    /* 非动力模式（CAMERA/OBSERVE/ENCODER/SERVO）：编译期彻底移除
     * motor_unlock/motor_set 路径，每周期强制停车锁零，仅保留安全零输出。
     * 不在此处 wheel_pi_reset()：RUNNING 观察时保留 PI 测量/假设输出供日志，
     * 非运行态的积分清零由 control_10ms 非运行分支负责；堵转判定已在
     * wheel_pi.c 按 TEST_MODE_POWERED 编译期禁用。 */
    (void)allow;
    (void)maxd;
    (void)smin;
    (void)smax;
    if (s_wdog_trip != 0u) {
        stop_mgr_force_fault((uint8)STOP_REASON_OUTLET_WDOG);
    }
    motor_stop_lock();
    servo_set_pulse(center);
    flags = OUTLET_CLAMP_ZERO;
    dl = 0;
    dr = 0;
    servo = center;
    s_prev_duty_l = 0;
    s_prev_duty_r = 0;
#endif

    if (out != 0) {
        out->base_pub = s_pub_base;
        out->dv_pub = s_pub_dv;
        out->tgt_l = s_pub_tgt_l;
        out->tgt_r = s_pub_tgt_r;
        out->duty_l = (int16)dl;
        out->duty_r = (int16)dr;
        out->servo_pub = servo;
        out->clamp_flags = (uint8)(s_target_flags | flags);
    }
}

void outlet_force_zero(void)
{
    s_lease_armed = 0u;
    s_miss_cnt = 0u;
    s_prev_duty_l = 0;
    s_prev_duty_r = 0;
    motor_stop_lock();
    servo_set_pulse(g_param.servo_center_us);
    /* 注意：不得清除 s_wdog_trip */
}

#if (TEST_MODE == TEST_MODE_SERVO)
void outlet_servo_test(uint16 pulse_us)
{
    uint16 servo = pulse_us;
    CarState_e st = stop_mgr_state();

    /* 仅 IDLE/CONFIG 允许扫掠；RUNNING/STOPPED/FAULT 由 control 维持中位 */
    if ((st != CAR_IDLE) && (st != CAR_CONFIG)) {
        return;
    }
    if (servo < g_param.servo_min_us) {
        servo = g_param.servo_min_us;
    }
    if (servo > g_param.servo_max_us) {
        servo = g_param.servo_max_us;
    }
    servo_set_pulse(servo);
}
#endif

void outlet_watchdog_isr(void)
{
    uint16 lease = g_param.outlet_lease_tick;

    if (s_lease_armed == 0u) {
        s_seen_hb = s_hb;
        s_miss_cnt = 0u;
        return;
    }
    if (s_hb != s_seen_hb) {
        s_seen_hb = s_hb;
        s_miss_cnt = 0u;
        return;
    }
    if (s_miss_cnt < 0xFFFFu) {
        s_miss_cnt++;
    }
    if (lease == 0u) {
        lease = 1u;
    }
    if ((s_miss_cnt >= lease) && (s_wdog_trip == 0u)) {
        s_wdog_trip = 1u;
        motor_emergency_zero();
    }
}

uint8 outlet_watchdog_tripped(void)
{
    return s_wdog_trip;
}

void outlet_clear_fault(void)
{
    s_wdog_trip = 0u;
    s_miss_cnt = 0u;
    s_seen_hb = s_hb;
}

int16 outlet_prev_duty_l(void)
{
    return s_prev_duty_l;
}

int16 outlet_prev_duty_r(void)
{
    return s_prev_duty_r;
}
