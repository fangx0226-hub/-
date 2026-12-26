/**
 * @file    servo_drv.c
 * @brief   L1 舵机硬件 PWM 驱动实现（已锁定：PA.0 = PWME_CH1P_PA0）
 * @layer   L1 hal
 *
 * 硬件绑定（培训 3.5 / 2026-12-25 主板 H14）：
 *   - 通道：PWME_CH1P_PA0（PA.0，H14.1 经 R37），硬件 PWM 50Hz（周期 20ms）
 *   - 占空比满量程 10000：中位 1500us → 750（1.5ms/20ms）
 *   - 培训样例实测参考：CENTER_DUTY = 750，±1° ≈ 2.8 duty
 *
 * 脉宽单位换算避免 float（AGENTS 二-9）：
 *   duty = pulse_us * PWM_DUTY_FULL / SERVO_PERIOD_US（先乘后除）
 */

#include "hal_drivers.h"
#include "zf_driver_pwm.h"

/* PWM 占空比满量程（与逐飞库 PWM_DUTY_MAX = 10000 对齐） */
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
    /* 硬件 PWM 通道初始化：PWME_CH1P_PA0，50Hz，初始占空比 0；
     * 随后 control_reset 会通过 servo_set_pulse 写入中位脉宽 */
    pwm_init(PWME_CH1P_PA0, SERVO_PWM_FREQ_HZ, 0u);
    s_pulse_us = g_param.servo_center_us;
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

    /* 硬件 PWM 输出（逐飞库 PWM_DUTY_MAX = 10000） */
    pwm_set_duty(PWME_CH1P_PA0, duty);

    s_pulse_us = clamped;
}
