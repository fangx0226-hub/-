/**
 * @file    blackbox.h
 * @brief   L4 黑匣子环形日志契约（36B 样本环 + 8B 事件环 + 冻结/分步转储）
 * @layer   L4 control
 *
 * 开关（config/hal_config.h）：
 *   DBG_LOG_EN  = 0：全部日志调用编译为空（不生成环缓冲/函数/代码）；
 *   LOG_RING_N  ：样本环深度 256（默认）或 128，10ms 一条覆盖 2.56s/1.28s；
 *   LOG_EVENT_N ：事件环深度 32（2 的幂）。
 *
 * 二进制导出格式（log_dump_step 每次输出一个帧；多字节小端）：
 *   帧 = SOF0(0xAA) SOF1(0x55) type(1) len(1) payload(len) crc16(2)
 *   crc16 = CRC-16/CCITT(0x1021,init 0xFFFF)，覆盖 type+len+payload。
 *   type=1 HEADER：payload 96B（见下）；type=2 SAMPLE：payload 36B；
 *   type=3 EVENT ：payload 8B。
 *
 * HEADER 96B 顺序（偏移）：
 *   0   magic "SCBB"          4   format_version(1)  5  header_size(96)
 *   6   test_mode             7   reserved
 *   8   fw_major  9 fw_minor  10 fw_patch  11 reserved
 *   12  build_id[16]
 *   28  param_version(u16)    30 param_size(u16)     32 param_crc(u16)
 *   34  ring_n(u16)           36 event_n(u16)
 *   38  sample_size(36)       39 event_size(8)
 *   40  tick_ms(u16)          42 enc_pulse_per_cm(u16)
 *   44  outlet_vmax_cm_s(u16) 46 diff_dv_max(u16)    48 wheel_out_max(u16)
 *   50  servo_center_us(u16)  52 servo_min_us(u16)   54 servo_max_us(u16)
 *   56  stall_out_thr(u16)    58 stall_spd_thr(u16)  60 enc_stale_confirm_tick(u16)
 *   62  line_hold_tick(u16)   64 lost_stop_tick(u16) 66 stale_max_tick(u16)
 *   68  sample_count(u16)     70 event_count(u16)    72 frozen_tick(u32)
 *   76  outlet_lease_tick(u16) 78 line_recover_frames(u16)
 *   80  spd_min_cm_s(u16)     82 spd_accel_step(u16)
 *   84  stall_tick_confirm(u16) 86 stall_enable_tick(u16)
 *   88  reserved(4)           92 reserved(2)
 *   94  header_crc16(u16，覆盖 0..93)
 *
 * SAMPLE 36B 顺序（小端）：
 *   tick(u32) frame_id(u32)
 *   enc_l(i16) enc_r(i16) meas_l(i16) meas_r(i16)
 *   base_req(i16) dv_req(i16) tgt_l(i16) tgt_r(i16)
 *   duty_l(i16) duty_r(i16) steer_us(i16) steer_err(i16)
 *   state(u8) stop_reason(u8) elem(u8) flags(u8)
 *
 * EVENT 8B 顺序：tick(u32) code(u8) arg0(u8) arg1(u16)
 *
 * 会话语义：一个日志会话 = 进入 RUNNING 到离开 RUNNING；离开时冻结后不再
 * 接收样本/事件（跨会话 KEY_RESET 不写入上一会话）。复盘若在同一日志内
 * 看到 FAULT 后再次 RUNNING，则必须存在 KEY_RESET 事件且中间经过 IDLE。
 */

#ifndef BLACKBOX_H
#define BLACKBOX_H

#include "app_types.h"
#include "hal_config.h"

#define LOG_FORMAT_VERSION   2u
#define LOG_HEADER_BYTES     96u
#define LOG_SAMPLE_BYTES     36u
#define LOG_EVENT_BYTES      8u
#define LOG_FRAME_OVERHEAD   6u    /* SOF(2) + type(1) + len(1) + crc16(2) */
#define LOG_FRAME_HDR_BYTES  4u    /* SOF(2) + type(1) + len(1) */
#define LOG_FRAME_CRC_BYTES  2u
#define LOG_TX_BUF_BYTES     (LOG_HEADER_BYTES + LOG_FRAME_OVERHEAD)

#define LOG_MAGIC_SCBB       0x42424353u  /* 小端字节序 "SCBB" */
#define LOG_SOF0             0xAAu
#define LOG_SOF1             0x55u
#define LOG_REC_TYPE_HEADER  1u
#define LOG_REC_TYPE_SAMPLE  2u
#define LOG_REC_TYPE_EVENT   3u

/* 样本 flags 位定义（与 ARCHITECT_BRIEF §5.4.3 一致） */
#define LOG_FLAG_VALID        0x01u
#define LOG_FLAG_IMG_STALE    0x02u
#define LOG_FLAG_GUARD_HOLD   0x04u
#define LOG_FLAG_CLAMP_SPEED  0x08u
#define LOG_FLAG_CLAMP_DV     0x10u
#define LOG_FLAG_CLAMP_DUTY   0x20u
#define LOG_FLAG_STALL        0x40u
#define LOG_FLAG_LEASE        0x80u

/* 事件码（KEY/ELEM/IMU/LIMIT 为后续扩展预留，当前已发射 STATE/STOP/
 * PARAM/BOOT/KEY_RESET；保留编码值避免日志协议漂移） */
#define LOG_EVT_STATE         1u
#define LOG_EVT_STOP          2u
#define LOG_EVT_KEY           3u
#define LOG_EVT_ELEM          4u
#define LOG_EVT_PARAM         5u
#define LOG_EVT_IMU           6u
#define LOG_EVT_LIMIT         7u
#define LOG_EVT_BOOT          8u
#define LOG_EVT_KEY_RESET     9u

typedef struct {
    uint32 tick;        /* 硬件 10ms tick */
    uint32 frame_id;    /* 最近消费视觉帧号 */
    int16  enc_l;       /* 本周期左轮原始增量 */
    int16  enc_r;       /* 本周期右轮原始增量 */
    int16  meas_l;      /* 左轮实测 cm/s */
    int16  meas_r;      /* 右轮实测 cm/s */
    int16  base_req;    /* speed_planner 原始目标 */
    int16  dv_req;      /* diff_ctrl 原始差速 */
    int16  tgt_l;       /* 出口限幅后左轮目标 */
    int16  tgt_r;       /* 出口限幅后右轮目标 */
    int16  duty_l;      /* 出口实际发布左占空比 */
    int16  duty_r;      /* 出口实际发布右占空比 */
    int16  steer_us;    /* 出口实际发布舵机脉宽 */
    int16  steer_err;   /* 中线偏差（像素） */
    uint8  state;       /* CarState_e */
    uint8  stop_reason; /* StopReason_e */
    uint8  elem;        /* 当前识别元素 */
    uint8  flags;       /* LOG_FLAG_* */
} LogSample_t;

typedef struct {
    uint32 tick;
    uint8  code;
    uint8  arg0;
    uint16 arg1;
} LogEvent_t;

/* 转储出口：返回 1=本帧已消费（可前进），0=暂不可发（保留当前记录下 tick 重试）。
 * 实测出口由 hal/debug_uart.c 提供；UART 引脚/波特率 TODO(LOCK) 前返回 0（反压）。 */
typedef uint8 (*LogTxSink_t)(const uint8 *data, uint16 len);

#if (DBG_LOG_EN != 0)

void log_init(void);
void log_session_reset(void);
void log_set_tx_sink(LogTxSink_t sink);
void log_sample_10ms(const LogSample_t *s);   /* 仅主循环 10ms 域 */
void log_event(uint8 code, uint8 arg0, uint16 arg1);
void log_freeze(void);                        /* 停车/故障冻结（幂等，保留冻结前历史） */
uint8 log_dump_step(void);                    /* 停稳态每 10ms 调用一次；1=还有，0=发完/不可发 */
uint8 log_available(void);                    /* 1=已冻结、sink 已绑定且尚有未转储记录 */

#else

#define log_init()                ((void)0)
#define log_session_reset()       ((void)0)
#define log_set_tx_sink(sink)     ((void)(sink))
#define log_sample_10ms(s)        ((void)(s))
#define log_event(code, arg0, arg1) ((void)0)
#define log_freeze()              ((void)0)
#define log_dump_step()           (0u)
#define log_available()           (0u)

#endif /* DBG_LOG_EN */

#endif /* BLACKBOX_H */
