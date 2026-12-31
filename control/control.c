/**
 * @file    control.c
 * @brief   L4 决策与控制层总入口（10ms 固定节拍编排 + 安全锁）
 * @layer   L4 control
 *
 * 周期纪律（AGENTS 一-14）：
 *   control_10ms() 由 scheduler 以固定 10ms tick 调用；
 *   TrackInfo 仅在消费端读取最新就绪帧，控制环周期不随图像帧率波动。
 *   时间基准由调度层传入的硬件 tick 提供，通过 control_now_tick() 查询，
 *   所有超时用无符号差值比较。
 *
 * 安全锁（AGENTS 一-13）：
 *   非 CAR_RUNNING 态下每个 10ms tick 持续执行
 *     ① outlet_force_zero()  强制双轮 PWM=0 + 舵机回中（唯一出口）
 *     ② wheel_pi_reset()     双轮 PI 积分清零（防发车暴冲）
 *     ③ 转向/差速/速度规划复位
 *
 * 里程换算（一-4 记距门控基准）：
 *   odom_cm = 累计脉冲和 / (2 * enc_pulse_per_cm)，先累加后整除
 *   （无 float；参数由 param_default 提供，实车标定）。
 */

#include "control.h"
#include "control_internal.h"
#include "guard.h"
#include "outlet.h"
#include "hal_drivers.h"

/* =====================================================================
 * 内部状态
 * ===================================================================== */
static uint32 s_now_tick = 0u;      /* 最近一次调度层传入的硬件 tick */
static int32  s_odom_pulse_acc = 0; /* 双轮累计脉冲和（保留余数防累计误差） */
static int32  s_odom_cm = 0;        /* 累计里程 cm（正向前累加语义） */

/* =====================================================================
 * 接口实现
 * ===================================================================== */
void control_init(void)
{
    s_now_tick = 0u;
    s_odom_pulse_acc = 0;
    s_odom_cm = 0;

    stop_mgr_init();
    guard_init();
    outlet_init();
    speed_planner_init();
    steer_ctrl_init();
    diff_ctrl_init();
    wheel_pi_init();
}

void control_reset(void)
{
    s_now_tick = 0u;
    s_odom_pulse_acc = 0;
    s_odom_cm = 0;

    stop_mgr_reset();
    guard_reset();
    outlet_reset();
    speed_planner_reset();
    steer_ctrl_reset();
    diff_ctrl_reset();
    wheel_pi_reset();

    /* 复位即回到安全态（唯一出口统一执行电机锁零 + 舵机中位） */
    outlet_force_zero();
}

void control_10ms(const TrackInfo_t *track, uint32 now_tick)
{
    int16 enc_l = 0;
    int16 enc_r = 0;
    uint16 ppc = 0u;
    CarState_e st = CAR_IDLE;
    OutletIn_t in;
    OutletOut_t out;
    int16 tgt_l = 0;
    int16 tgt_r = 0;
    uint32 run_ticks = 0u;
    uint8 running = 0u;

    s_now_tick = now_tick;

    /* 编码器增量每 10ms 读取并清零（无论状态，保证计数不积压） */
    encoder_read_clear(&enc_l, &enc_r);

    st = stop_mgr_state();
    if (st == CAR_RUNNING) {
        /* 里程累计（脉冲和/2 为平均轮脉冲，再除以脉冲/厘米） */
        s_odom_pulse_acc += (int32)enc_l + (int32)enc_r;
        ppc = g_param.enc_pulse_per_cm;
        if (ppc == 0u) {
            ppc = 1u;
        }
        s_odom_cm = s_odom_pulse_acc / ((int32)ppc * 2);
    }

    /* 保护层：图像新鲜度、中线滞回/锁存、单路编码器停更 */
    running = (st == CAR_RUNNING) ? 1u : 0u;
    run_ticks = stop_mgr_run_ticks();
    guard_10ms(now_tick, track, enc_l, enc_r,
               wheel_pi_meas_l(), wheel_pi_meas_r(),
               outlet_prev_duty_l(), outlet_prev_duty_r(),
               running, run_ticks);

    /* 1. 安全/停车状态机（先处理停止请求，再更新控制输出，培训 5.4.1） */
    stop_mgr_10ms(enc_l, enc_r, track, s_odom_cm);
    st = stop_mgr_state();

    if (st == CAR_RUNNING) {
        /* 2. 运行态：固定 10ms 控制链 */
        speed_planner_10ms(track);      /* 优先级链 + 历史预减速 → 目标速度 */
        steer_ctrl_10ms(track);         /* 动态前瞻 + 限幅链 PD → 舵机脉宽 */
        diff_ctrl_10ms(track);          /* 外环差速 Δv */

        in.base_req = speed_planner_target_cm_s();
        in.dv_req = diff_ctrl_dv_cm_s();
        in.servo_req = steer_ctrl_servo_us();
        in.allow = (guard_hold() == 0u) ? 1u : 0u;

        /* 出口阶段 A：目标限幅；hold 时目标强制 0 */
        (void)outlet_targets(&in, &tgt_l, &tgt_r);
        if (in.allow != 0u) {
            wheel_pi_10ms(tgt_l, tgt_r, enc_l, enc_r);
        } else {
            wheel_pi_reset();
        }
        /* 出口阶段 B：物理限幅 + 同 tick 堵转保护 + 唯一写 HAL */
        outlet_publish(&in, wheel_pi_out_l(), wheel_pi_out_r(), now_tick, &out);
        return;
    }

    /* 3. 非运行态：停车安全锁持续生效（每 10ms 清零，防积分饱和/暴冲） */
    outlet_force_zero();
    wheel_pi_reset();
    steer_ctrl_reset();
    diff_ctrl_reset();
    speed_planner_reset();
}

uint32 control_now_tick(void)
{
    return s_now_tick;
}

int32 control_odom_cm(void)
{
    return s_odom_cm;
}
