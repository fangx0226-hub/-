/**
 * @file    outlet.h
 * @brief   L4 唯一出口契约（目标限幅 + 物理输出限幅 + 出口看门狗）
 * @layer   L4 control
 *
 * 纪律：motor_set / motor_unlock / servo_set_pulse 只允许本模块调用；
 * 其余控制逻辑只能经 outlet_targets()/outlet_publish() 输出。
 */

#ifndef OUTLET_H
#define OUTLET_H

#include "app_types.h"
#include "hal_config.h"

/* 出口钳位标志位（写入日志 flags） */
#define OUTLET_CLAMP_ZERO    0x01u   /* allow=0/故障/看门狗，强制零 */
#define OUTLET_CLAMP_SPEED   0x02u   /* 速度或单轮目标被钳位 */
#define OUTLET_CLAMP_DV      0x04u   /* 差速被钳位 */
#define OUTLET_CLAMP_DUTY    0x08u   /* 占空比被钳位 */
#define OUTLET_CLAMP_SERVO   0x10u   /* 舵机脉宽被钳位 */

typedef struct {
    int16  base_req;     /* speed_planner 目标，cm/s */
    int16  dv_req;       /* diff_ctrl 差速，cm/s */
    uint16 servo_req;    /* steer_ctrl 舵机脉宽，us */
    uint8  allow;        /* 1=允许动力；0=强制零/安全态 */
} OutletIn_t;

typedef struct {
    int16  base_pub;
    int16  dv_pub;
    int16  tgt_l;
    int16  tgt_r;
    int16  duty_l;
    int16  duty_r;
    uint16 servo_pub;
    uint8  clamp_flags;
} OutletOut_t;

void outlet_init(void);
void outlet_reset(void);        /* 复位工作态，不清除看门狗故障锁存 */
/* 阶段 A：限幅并计算送往 wheel_pi 的左右目标轮速 */
uint8 outlet_targets(const OutletIn_t *in, int16 *tgt_l, int16 *tgt_r);
/* 阶段 B：物理输出限幅 + 安全锁 + 同 tick 堵转保护 + 写 HAL */
void outlet_publish(const OutletIn_t *in, int16 duty_l, int16 duty_r,
                    uint32 now_tick, OutletOut_t *out);
void outlet_force_zero(void);   /* 停车态强制零输出，不解除看门狗故障锁存 */
#if (TEST_MODE == TEST_MODE_SERVO)
void outlet_servo_test(uint16 pulse_us); /* 仅 SERVO 测试模式：限幅后写舵机，永不解锁电机 */
#endif
void outlet_watchdog_isr(void); /* 10ms 定时器 ISR 内调用 */
uint8 outlet_watchdog_tripped(void);
void outlet_clear_fault(void);  /* 仅显式复位（KEY3）路径调用 */
int16 outlet_prev_duty_l(void);
int16 outlet_prev_duty_r(void);

#endif /* OUTLET_H */
