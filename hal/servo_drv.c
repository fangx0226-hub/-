/**
 * @file    servo_drv.c
 * @brief   L1 舵机硬件 PWM 驱动实现
 * @layer   L1 hal
 *
 * 输出：硬件 PWM 写脉宽（软件 PWM 方案已在 STC32G 移植中废弃，
 *   GND22 AUDIT 模块四-5 红利）。占空比 = pulse_us / 周期。
 *
 * 逐飞库对接：逐飞库 PWM API（zf_driver_pwm）；
 *   SERVO_PIN_SEL == SERVO_PIN_P13_PA0 默认通道，P16/P17/P22 切换宏
 *   已预置（hal_config.h）；通道号 TODO(LOCK) 实车绑定。
 *
 * 脉宽单位换算避免 float（AGENTS 二-9）：
 *   duty = pulse_us * PWM_DUTY_FULL / SERVO_PERIOD_US（先乘后除）
 */

#include "hal_drivers.h"

/* 舵机 PWM 周期，us（50Hz 标准舵机 20ms；
 * 数字舵机 250Hz(4ms) 高频方案时本常量+注释同步修改，AGENTS 二-11）
 * TODO(LOCK): 按最终舵机型号锁定 */
#define SERVO_PERIOD_US     20000u

/* PWM 占空比满量程（与逐飞库 0~10000 制式对齐） */
#define PWM_DUTY_FULL       10000u

/* =====================================================================
 * 内部状态
 * ===================================================================== */
static uint16 s_pulse_us = 1500u;   /* 当前脉宽（限位内） */

/* =====================================================================
 * 接口实现
 * ===================================================================== */
void servo_init(void)
{
    /* 硬件 PWM 通道初始化（逐飞库 pwm_init：SERVO_PIN_SEL 选定通道，
     * 周期 SERVO_PERIOD_US）；初始输出中位 1500us */
    s_pulse_us = 1500u;
    /* PWM 占空比写入（逐飞库 pwm_set_duty(通道, duty)）：
     *   duty = 1500 * PWM_DUTY_FULL / SERVO_PERIOD_US */
}

void servo_set_pulse(uint16 pulse_us)
{
    uint16 clamped = 0;
    uint32 duty = 0;

    /* 机械限位钳位（param 下限/上限，防打角过限损坏舵机） */
    clamped = (uint16)CLAMP((int32)pulse_us,
                            (int32)g_param.servo_min_us,
                            (int32)g_param.servo_max_us);

    /* 定点占空比换算：先乘后除，无 float */
    duty = ((uint32)clamped * PWM_DUTY_FULL) / SERVO_PERIOD_US;

    /* PWM 占空比写入（逐飞库 pwm_set_duty(SERVO通道, duty)）
     * TODO(LOCK): SERVO_PIN_SEL → 逐飞库通道号实车绑定 */
    (void)duty;

    s_pulse_us = clamped;
}