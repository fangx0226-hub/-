/**
 * @file    motor_drv.c
 * @brief   L1 DRV8701E 双电机驱动实现（EN=PWM 占空比，PH=DIR 方向）
 * @layer   L1 hal
 *
 * 硬件绑定（已锁定，培训 3.3 / 2026-12-25 主板 H19 + DRV8701 双驱板）：
 *   - 左轮：EN_1 = PWMB_CH4_P77（P7.7），PH_1 = IO_P76（P7.6）
 *   - 右轮：EN_2 = PWMB_CH2_P75（P7.5），PH_2 = IO_P74（P7.4）
 *   - 主板 H19 与驱动板 P1 一一对应；驱动板 U4 SN74HC125 缓冲后接
 *     DRV8701E 的 EN/PH（P1.1=PH_L, P1.2=PH_R, P1.5=EN_L, P1.6=EN_R）
 *   - PWM 频率 10kHz，占空比满量程 10000（逐飞库 PWM_DUTY_MAX）
 *   - 方向约定：正占空比=前进 → PH=0；负占空比=倒转 → PH=1
 *     （培训 3.3：LAB_REVERSE=0 时方向脚低）
 *
 * 安全设计（AGENTS 一-13）：
 *   nSLEEP 由驱动板 SW1 物理开关控制（接 3.3V LDO，MCU 无权操作）→
 *   停车锁纯软件义务：未发车/停车态 motor_stop_lock() 强制 PWM=0；
 *   IAP 校验用 motor_pwm_all_zero() 查询。
 * 换向保护：方向切换时插入 1 个控制周期 0 占空比软停，防直通冲击。
 */

#include "hal_drivers.h"
#include "zf_driver_gpio.h"
#include "zf_driver_pwm.h"

/* =====================================================================
 * 内部状态
 *   s_dir_l/s_dir_r：当前输出方向（-1 倒转 / 0 停止 / +1 前进）
 *   s_lock：停车锁标志（置位期间 set 调用被拒绝并归零）
 * ===================================================================== */
static int8  s_dir_l = 0;
static int8  s_dir_r = 0;
static uint8 s_lock = 0;

/* 单轮输出分解：duty(int16, 正=前进) → EN(PWM 占空比) + PH(DIR 电平) */
static void motor_out_single(int8 *cur_dir, int16 duty,
                             pwm_channel_enum en_ch, gpio_pin_enum ph_pin)
{
    int8 new_dir = 0;
    uint16 abs_duty = 0;

    /* 停车锁：强制 0 输出（调用侧已拦截，此处双保险） */
    if (s_lock != 0) {
        *cur_dir = 0;
        pwm_set_duty(en_ch, 0u);
        gpio_set_level(ph_pin, 0u);
        return;
    }

    if (duty > 0) {
        new_dir = 1;
    } else if (duty < 0) {
        new_dir = -1;
    } else {
        new_dir = 0;
    }

    /* 方向切换检测：当前方向与目标方向冲突时插入 1 周期 0 占空比软停 */
    if ((*cur_dir != 0) && (new_dir != 0) && (*cur_dir != new_dir)) {
        pwm_set_duty(en_ch, 0u);            /* 本周期 PWM=0 软停 */
        if (new_dir < 0) {
            gpio_set_level(ph_pin, 1u);     /* PH=1 倒转 */
        } else {
            gpio_set_level(ph_pin, 0u);     /* PH=0 前进 */
        }
        *cur_dir = new_dir;                 /* 下一周期恢复输出 */
        return;
    }

    /* 正常输出：EN=PWM=|duty|，PH=方向 */
    abs_duty = (uint16)ABS_I32((int32)duty);
    if (abs_duty > (uint16)MOTOR_PWM_DUTY_MAX) {
        abs_duty = (uint16)MOTOR_PWM_DUTY_MAX;
    }
    if (new_dir < 0) {
        gpio_set_level(ph_pin, 1u);
    } else {
        gpio_set_level(ph_pin, 0u);
    }
    pwm_set_duty(en_ch, (uint32)abs_duty);

    *cur_dir = new_dir;
}

/* =====================================================================
 * 接口实现
 * ===================================================================== */
void motor_init(void)
{
    /* PH 方向口推挽输出初始 0（前进/低电平） */
    gpio_init(IO_P76, GPO, 0u, GPO_PUSH_PULL);     /* 左轮 PH_1 */
    gpio_init(IO_P74, GPO, 0u, GPO_PUSH_PULL);     /* 右轮 PH_2 */

    /* PWM 通道：左轮 PWMB_CH4_P77、右轮 PWMB_CH2_P75，10kHz 初始占空比 0 */
    pwm_init(PWMB_CH4_P77, MOTOR_PWM_FREQ_HZ, 0u);
    pwm_init(PWMB_CH2_P75, MOTOR_PWM_FREQ_HZ, 0u);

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
    ld = (int16)CLAMP((int32)l_duty, -(int32)MOTOR_PWM_DUTY_MAX,
                      (int32)MOTOR_PWM_DUTY_MAX);
    rd = (int16)CLAMP((int32)r_duty, -(int32)MOTOR_PWM_DUTY_MAX,
                      (int32)MOTOR_PWM_DUTY_MAX);

    motor_out_single(&s_dir_l, ld, PWMB_CH4_P77, IO_P76);
    motor_out_single(&s_dir_r, rd, PWMB_CH2_P75, IO_P74);
}

void motor_stop_lock(void)
{
    /* 双轮 PWM=0 + PH=0 + 方向清零 + 锁存标志置位 */
    pwm_set_duty(PWMB_CH4_P77, 0u);
    pwm_set_duty(PWMB_CH2_P75, 0u);
    gpio_set_level(IO_P76, 0u);
    gpio_set_level(IO_P74, 0u);
    s_dir_l = 0;
    s_dir_r = 0;
    s_lock = 1;
}

uint8 motor_pwm_all_zero(void)
{
    /* 锁定态无条件视为 PWM=0；非锁定态要求双轮方向均归零 */
    if (s_lock != 0u) {
        return 1u;
    }
    if ((s_dir_l == 0) && (s_dir_r == 0)) {
        return 1u;
    }
    return 0u;
}
