/**
 * @file    test_modes.c
 * @brief   编译期测试模式实现（P1 纯软件骨架）
 * @layer   app
 *
 * 当前 P1 骨架实现：
 *   - TEST_MODE_SERVO：电机锁零前提下按 steer_rate_us_per_tick 做
 *     中位→下限→上限→中位连续扫掠（经 outlet_servo_test 唯一出口；
 *     outlet_servo_test 仅 IDLE/CONFIG 允许输出，其余状态仍中位）；
 *   - 其他模式：周期钩子保持安全零输出/由常规控制链处理；
 *     后续按 ARCHITECT_BRIEF §5.3.2 补齐 CAMERA/ENCODER/OBSERVE/BENCH 细节。
 * 注意：本模块不出现 motor_set/motor_unlock/servo_set_pulse 直调，
 *   非动力模式在 outlet.c/motor_drv.c 编译期已移除电机解锁路径。
 */

#include "test_modes.h"
#include "hal_config.h"
#include "outlet.h"

#if (TEST_MODE == TEST_MODE_SERVO)
static uint16 s_servo_cur_us = 0u;
static int8   s_servo_dir = -1;     /* -1=向 servo_min_us 扫，+1=向 servo_max_us 扫 */
#endif

void test_modes_init(void)
{
#if (TEST_MODE == TEST_MODE_SERVO)
    s_servo_cur_us = g_param.servo_center_us;
    s_servo_dir = -1;
    outlet_servo_test(s_servo_cur_us);
#else
    /* 其他模式：无额外上电动作；控制链与出口保持安全零输出 */
#endif
}

void test_modes_10ms(uint32 now_tick)
{
#if (TEST_MODE == TEST_MODE_SERVO)
    int32  next = 0;
    uint16 rate = g_param.steer_rate_us_per_tick;

    (void)now_tick;
    if (rate == 0u) {
        rate = 1u;
    }
    if (s_servo_dir > 0) {
        next = (int32)s_servo_cur_us + (int32)rate;
    } else {
        next = (int32)s_servo_cur_us - (int32)rate;
    }
    if (next <= (int32)g_param.servo_min_us) {
        next = (int32)g_param.servo_min_us;
        s_servo_dir = 1;
    } else if (next >= (int32)g_param.servo_max_us) {
        next = (int32)g_param.servo_max_us;
        s_servo_dir = -1;
    }
    s_servo_cur_us = (uint16)next;
    outlet_servo_test(s_servo_cur_us);
#else
    (void)now_tick;
#endif
}
