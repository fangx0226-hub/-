/**
 * @file    guard.h
 * @brief   L4 轻量保护层（图像新鲜度/中线滞回/单路编码器停更）
 * @layer   L4 control
 *
 * 所有时间比较基于传入的 10ms 硬件 tick（由 control_now_tick() 取得），
 * 使用无符号差值；中线恢复计数只在真实新帧上增加，禁止用重复 tick 充数。
 */

#ifndef GUARD_H
#define GUARD_H

#include "app_types.h"

void guard_init(void);
void guard_reset(void);
void guard_10ms(uint32 now_tick, const TrackInfo_t *track,
                int16 enc_l_delta, int16 enc_r_delta,
                int16 meas_l_cm_s, int16 meas_r_cm_s,
                int16 duty_l, int16 duty_r,
                uint8 running, uint32 run_ticks);
uint8 guard_hold(void);             /* 1=出口应强制零输出 */
uint8 guard_fault(void);            /* 1=硬故障锁存（编码器停更等） */
uint8 guard_stop_latched(void);     /* 1=丢线/停帧超时锁存停车 */
uint8 guard_arm_ok(uint32 now_tick, const TrackInfo_t *track);
uint8 guard_reason(void);           /* StopReason_e */
void guard_clear_fault(void);       /* 仅显式复位（KEY3）路径调用 */

#endif /* GUARD_H */
