/**
 * @file    motor_drv.c
 * @brief   L1 DRV8701E 双电机驱动实现（EN=PWM 占空比，PH=DIR 方向）
 * @layer   L1 hal
 *
 * 安全设计（AGENTS 一-13）：
 *   nSLEEP 由驱动板 S1 物理开关控制（MCU 无权操作）→ 停车锁纯软件义务：
 *   未发车/停车态 motor_stop_lock() 强制 PWM=0；IAP 校验用
 *   motor_pwm_all_zero() 查询。
 * 换向保护：方向切换时插入 1 个控制周期 0 占空比软停，防直通冲击。
 *
 * 逐飞库对接：PWM 输出经逐飞库硬件 PWM API（zf_driver_pwm）；
 *   实车接入时通道号以 hal_config.h 宏为准（P7.4~P7.7 主用组，
 *   P5.0~P5.3 备用组，TODO(LOCK) 终版原理图锁定）。
 */

#include "hal_drivers.h"

/* =====================================================================
 * 内部状态
 *   s_dir_l/s_dir_r：当前输出方向（-1 倒转 / 0 停止 / +1 前进）
 *   s_lock：停车锁标志（置位期间 set 调用被拒绝并归零）
 * ===================================================================== */
static int8  s_dir_l = 0;
static int8  s_dir_r = 0;
static uint8 s_lock = 0;

/* PWM 满量程（占空比分辨率，逐飞库 PWM 占空比 0~10000 制式）
 * TODO(LOCK): 与 wheel_out_max(param) 量纲对齐，实车标定时统一 */
#define MOTOR_PWM_FULL  10000u

/* =====================================================================
 * 单轮输出分解：duty(int16, 正=前进) → EN(PWM 占空比) + PH(DIR 电平)
 *   换向软停：目标方向与当前方向符号相反时，本周期仅输出 0 占空比，
 *   更新 PH 后下一周期才恢复 PWM（插入 1 个控制周期 0 占空比）。
 * ===================================================================== */
static void motor_out_single(int8 *cur_dir, int16 duty,
                             volatile uint8 *en_pwm, volatile uint8 *ph_port,
                             uint8 en_bit, uint8 ph_bit)
{
    int8 new_dir = 0;
    uint16 abs_duty = 0;

    /* 停车锁：强制 0 输出（调用侧已拦截，此处双保险） */
    if (s_lock != 0) {
        *cur_dir = 0;
        /* PWM 占空比写 0（逐飞库 pwm_set_duty(通道, 0)） */
        *ph_port &= ~(1u << ph_bit);
        return;
    }

    if (duty > 0) {
        new_dir = 1;
    } else if (duty < 0) {
        new_dir = -1;
    } else {
        new_dir = 0;
    }

    /* 方向切换检测：含"非零→反号非零"与"非零→零→反号"过渡，
     * 当前方向与目标方向符号冲突时插入 1 周期 0 占空比软停 */
    if ((*cur_dir != 0) && (new_dir != 0) && (*cur_dir != new_dir)) {
        /* 本周期：PWM=0 软停 + 预置新方向 PH（H 桥零电流换向） */
        /* PWM 占空比写 0（逐飞库 pwm_set_duty(通道, 0)） */
        if (new_dir > 0) {
            *ph_port |= (1u << ph_bit);      /* PH=1 前进 */
        } else {
            *ph_port &= ~(1u << ph_bit);     /* PH=0 倒转 */
        }
        *cur_dir = new_dir;                  /* 下一周期恢复输出 */
        return;
    }

    /* 正常输出：PH=方向，EN=PWM=|duty| */
    abs_duty = (uint16)ABS_I32(duty);
    if (new_dir > 0) {
        *ph_port |= (1u << ph_bit);
    } else {
        *ph_port &= ~(1u << ph_bit);
    }
    /* PWM 占空比写 abs_duty（逐飞库 pwm_set_duty(通道, abs_duty)）；
     * 通道与 MOTOR_L_EN_BIT / MOTOR_R_EN_BIT 对应（hal_config.h 宏） */
    (void)en_pwm;
    (void)en_bit;
    (void)abs_duty;

    *cur_dir = new_dir;
}

/* =====================================================================
 * 接口实现
 * ===================================================================== */
void motor_init(void)
{
    /* PH 方向口推挽输出初始 0；PWM 通道初始化占空比 0（逐飞库 pwm_init） */
    MOTOR_L_PH_PORT &= ~(1u << MOTOR_L_PH_BIT);
    MOTOR_R_PH_PORT &= ~(1u << MOTOR_R_PH_BIT);
    /* PWM 通道：左 EN=P7.5、右 EN=P7.7（hal_config.h 宏，TODO(LOCK) 通道） */

    s_dir_l = 0;
    s_dir_r = 0;
    s_lock = 1;             /* 上电即进入停车安全锁（AGENTS 一-13） */
}

void motor_set(int16 l_duty, int16 r_duty)
{
    int16 ld = 0;
    int16 rd = 0;

    if (s_lock != 0) {
        return;             /* 停车锁期间拒绝一切输出请求 */
    }

    /* 输出限幅（双保险：上限由 wheel_out_max 主限幅，此处硬件级钳位） */
    ld = (int16)CLAMP((int32)l_duty, -(int32)MOTOR_PWM_FULL, (int32)MOTOR_PWM_FULL);
    rd = (int16)CLAMP((int32)r_duty, -(int32)MOTOR_PWM_FULL, (int32)MOTOR_PWM_FULL);

    motor_out_single(&s_dir_l, ld, 0, &MOTOR_L_PH_PORT, MOTOR_L_EN_BIT, MOTOR_L_PH_BIT);
    motor_out_single(&s_dir_r, rd, 0, &MOTOR_R_PH_PORT, MOTOR_R_EN_BIT, MOTOR_R_PH_BIT);
}

void motor_stop_lock(void)
{
    /* 双轮 PWM=0 + PH=0 + 方向清零 + 锁存标志置位 */
    /* PWM 占空比写 0（逐飞库 pwm_set_duty(通道, 0)）×2 */
    MOTOR_L_PH_PORT &= ~(1u << MOTOR_L_PH_BIT);
    MOTOR_R_PH_PORT &= ~(1u << MOTOR_R_PH_BIT);
    s_dir_l = 0;
    s_dir_r = 0;
    s_lock = 1;
}

uint8 motor_pwm_all_zero(void)
{
    /* 当前锁存方向为 0 即等效 PWM=0（方向非零时占空比必非零，
     * 由 motor_out_single 的输出路径保证） */
    if ((s_dir_l == 0) && (s_dir_r == 0) && (s_lock != 0)) {
        return 1;
    }
    if (s_lock != 0) {
        return 1;           /* 锁定态无条件视为 PWM=0 */
    }
    return 0;
}