/**
 * @file    blackbox.c
 * @brief   L4 黑匣子环形日志实现（P1 纯软件骨架；无 printf/动态内存/浮点）
 * @layer   L4 control
 *
 * 运行策略（对应 ARCHITECT_BRIEF §5.4.4）：
 *   - 10ms 主循环调用 log_sample_10ms()：固定 36B 样本写入 XDATA 环形缓冲，
 *     覆盖最旧，无阻塞；事件通过 log_event() 写 8B 事件环；
 *   - 离开 RUNNING（停车/故障）时 log_freeze() 冻结快照并停止覆盖，
 *     保留触发前最多 LOG_RING_N 条历史；
 *   - 停稳态由 scheduler 每次 10ms 调用 log_dump_step()，每步通过 TxSink
 *     输出一帧（HEADER→EVENT→SAMPLE 顺序），不阻塞控制环；
 *   - DBG_LOG_EN=0 时本文件编译为空（header 中 API 折叠为空宏）。
 */

#include "blackbox.h"

#if (DBG_LOG_EN != 0)

#include "version.h"
#include "control.h"
#include "hal_drivers.h"

#if (LOG_RING_N != 128) && (LOG_RING_N != 256)
#error "LOG_RING_N must be 128 or 256"
#endif

#if (LOG_EVENT_N != 16) && (LOG_EVENT_N != 32) && (LOG_EVENT_N != 64)
#error "LOG_EVENT_N must be 16, 32 or 64"
#endif

typedef char log_sample_size_check[(sizeof(LogSample_t) == LOG_SAMPLE_BYTES) ? 1 : -1];
typedef char log_event_size_check[(sizeof(LogEvent_t) == LOG_EVENT_BYTES) ? 1 : -1];
typedef char log_build_id_len_check[(sizeof(BUILD_ID) - 1u <= BUILD_ID_MAX_BYTES) ? 1 : -1];

#define LOG_BUILD_ID_BYTES   16u

/* =====================================================================
 * 内部状态（大缓冲驻留 XDATA；仅主循环访问，无 ISR 并发）
 * ===================================================================== */
static XDATA uint8 s_sample_ring[LOG_RING_N][LOG_SAMPLE_BYTES];
static XDATA uint8 s_event_ring[LOG_EVENT_N][LOG_EVENT_BYTES];
static XDATA uint8 s_tx_buf[LOG_TX_BUF_BYTES];

static const CODE char s_build_id[] = BUILD_ID;

typedef struct {
    uint16 param_ver;
    uint16 param_size;
    uint16 param_crc;
    uint16 enc_pulse_per_cm;
    uint16 outlet_vmax_cm_s;
    uint16 diff_dv_max;
    uint16 wheel_out_max;
    uint16 servo_center_us;
    uint16 servo_min_us;
    uint16 servo_max_us;
    uint16 stall_out_thr;
    uint16 stall_spd_thr;
    uint16 enc_stale_confirm_tick;
    uint16 line_hold_tick;
    uint16 lost_stop_tick;
    uint16 stale_max_tick;
    uint16 outlet_lease_tick;
    uint16 line_recover_frames;
    uint16 spd_min_cm_s;
    uint16 spd_accel_step;
    uint16 stall_tick_confirm;
    uint16 stall_enable_tick;
} LogCfg_t;

static XDATA LogCfg_t s_cfg;
static LogTxSink_t s_sink = 0;

static uint8  s_initialized = 0u;
static uint8  s_frozen = 0u;
static uint16 s_smp_head = 0u;
static uint16 s_smp_count = 0u;
static uint16 s_ev_head = 0u;
static uint16 s_ev_count = 0u;

/* 冻结快照（转储索引与计数） */
static uint16 s_dump_smp_start = 0u;
static uint16 s_dump_ev_start = 0u;
static uint16 s_dump_smp_count = 0u;
static uint16 s_dump_ev_count = 0u;
static uint16 s_dump_total = 0u;
static uint16 s_dump_pos = 0u;
static uint32 s_frozen_tick = 0u;

/* =====================================================================
 * 内部工具：小端序列化与 CRC-16/CCITT（0x1021，初值 0xFFFF）
 * ===================================================================== */
static uint16 log_crc16(const uint8 *data, uint16 len)
{
    uint16 crc = 0xFFFFu;
    uint16 i = 0u;
    uint8  bit = 0u;

    for (i = 0u; i < len; i++) {
        crc ^= (uint16)((uint16)data[i] << 8);
        for (bit = 0u; bit < 8u; bit++) {
            if ((crc & 0x8000u) != 0u) {
                crc = (uint16)((uint16)(crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16)(crc << 1);
            }
        }
    }
    return crc;
}

static uint8 *log_put_u16(uint8 *p, uint16 v)
{
    p[0] = (uint8)(v & 0xFFu);
    p[1] = (uint8)((v >> 8) & 0xFFu);
    return (p + 2);
}

static uint8 *log_put_u32(uint8 *p, uint32 v)
{
    p[0] = (uint8)(v & 0xFFu);
    p[1] = (uint8)((v >> 8) & 0xFFu);
    p[2] = (uint8)((v >> 16) & 0xFFu);
    p[3] = (uint8)((v >> 24) & 0xFFu);
    return (p + 4);
}

static void log_pack_sample(const LogSample_t *s, uint8 *p)
{
    uint8 *q = p;

    q = log_put_u32(q, s->tick);
    q = log_put_u32(q, s->frame_id);
    q = log_put_u16(q, (uint16)s->enc_l);
    q = log_put_u16(q, (uint16)s->enc_r);
    q = log_put_u16(q, (uint16)s->meas_l);
    q = log_put_u16(q, (uint16)s->meas_r);
    q = log_put_u16(q, (uint16)s->base_req);
    q = log_put_u16(q, (uint16)s->dv_req);
    q = log_put_u16(q, (uint16)s->tgt_l);
    q = log_put_u16(q, (uint16)s->tgt_r);
    q = log_put_u16(q, (uint16)s->duty_l);
    q = log_put_u16(q, (uint16)s->duty_r);
    q = log_put_u16(q, (uint16)s->steer_us);
    q = log_put_u16(q, (uint16)s->steer_err);
    q[0] = s->state;
    q[1] = s->stop_reason;
    q[2] = s->elem;
    q[3] = s->flags;
    (void)q;
}

static void log_pack_event(uint32 tick, uint8 code, uint8 arg0, uint16 arg1, uint8 *p)
{
    uint8 *q = p;

    q = log_put_u32(q, tick);
    q[0] = code;
    q[1] = arg0;
    q = log_put_u16(q + 2, arg1);
    (void)q;
}

/* =====================================================================
 * 配置快照与头记录组装
 * ===================================================================== */
static void log_capture_cfg(void)
{
    s_cfg.param_ver = (uint16)PARAM_VERSION;
    s_cfg.param_size = (uint16)sizeof(Param_t);
    s_cfg.param_crc = g_param.crc16;
    s_cfg.enc_pulse_per_cm = g_param.enc_pulse_per_cm;
    s_cfg.outlet_vmax_cm_s = g_param.outlet_vmax_cm_s;
    s_cfg.diff_dv_max = (uint16)g_param.diff_dv_max;
    s_cfg.wheel_out_max = (uint16)g_param.wheel_out_max;
    s_cfg.servo_center_us = g_param.servo_center_us;
    s_cfg.servo_min_us = g_param.servo_min_us;
    s_cfg.servo_max_us = g_param.servo_max_us;
    s_cfg.stall_out_thr = g_param.stall_out_thr;
    s_cfg.stall_spd_thr = g_param.stall_spd_thr;
    s_cfg.enc_stale_confirm_tick = g_param.enc_stale_confirm_tick;
    s_cfg.line_hold_tick = g_param.line_hold_tick;
    s_cfg.lost_stop_tick = g_param.lost_stop_tick;
    s_cfg.stale_max_tick = (uint16)g_param.stale_max_tick;
    s_cfg.outlet_lease_tick = g_param.outlet_lease_tick;
    s_cfg.line_recover_frames = (uint16)g_param.line_recover_frames;
    s_cfg.spd_min_cm_s = g_param.spd_min_cm_s;
    s_cfg.spd_accel_step = g_param.spd_accel_step;
    s_cfg.stall_tick_confirm = g_param.stall_tick_confirm;
    s_cfg.stall_enable_tick = g_param.stall_enable_tick;
}

static void log_build_header_payload(uint8 *p)
{
    uint8 *q = p;
    uint8  i = 0u;
    uint16 crc = 0u;

    q = log_put_u32(q, LOG_MAGIC_SCBB); /* "SCBB"（小端字节序 53 43 42 42） */
    q[0] = (uint8)LOG_FORMAT_VERSION;
    q[1] = (uint8)LOG_HEADER_BYTES;
    q[2] = (uint8)TEST_MODE;
    q[3] = 0u;
    q[4] = (uint8)FW_VERSION_MAJOR;
    q[5] = (uint8)FW_VERSION_MINOR;
    q[6] = (uint8)FW_VERSION_PATCH;
    q[7] = 0u;
    q += 8;

    i = 0u;
    while ((i < LOG_BUILD_ID_BYTES) && (s_build_id[i] != '\0')) {
        q[i] = (uint8)s_build_id[i];
        i++;
    }
    while (i < LOG_BUILD_ID_BYTES) {
        q[i] = 0u;
        i++;
    }
    q += LOG_BUILD_ID_BYTES;

    q = log_put_u16(q, s_cfg.param_ver);
    q = log_put_u16(q, s_cfg.param_size);
    q = log_put_u16(q, s_cfg.param_crc);
    q = log_put_u16(q, (uint16)LOG_RING_N);
    q = log_put_u16(q, (uint16)LOG_EVENT_N);
    q[0] = (uint8)LOG_SAMPLE_BYTES;
    q[1] = (uint8)LOG_EVENT_BYTES;
    q += 2;
    q = log_put_u16(q, (uint16)SYS_TICK_MS);
    q = log_put_u16(q, s_cfg.enc_pulse_per_cm);
    q = log_put_u16(q, s_cfg.outlet_vmax_cm_s);
    q = log_put_u16(q, s_cfg.diff_dv_max);
    q = log_put_u16(q, s_cfg.wheel_out_max);
    q = log_put_u16(q, s_cfg.servo_center_us);
    q = log_put_u16(q, s_cfg.servo_min_us);
    q = log_put_u16(q, s_cfg.servo_max_us);
    q = log_put_u16(q, s_cfg.stall_out_thr);
    q = log_put_u16(q, s_cfg.stall_spd_thr);
    q = log_put_u16(q, s_cfg.enc_stale_confirm_tick);
    q = log_put_u16(q, s_cfg.line_hold_tick);
    q = log_put_u16(q, s_cfg.lost_stop_tick);
    q = log_put_u16(q, s_cfg.stale_max_tick);
    q = log_put_u16(q, s_dump_smp_count);
    q = log_put_u16(q, s_dump_ev_count);
    q = log_put_u32(q, s_frozen_tick);
    q = log_put_u16(q, s_cfg.outlet_lease_tick);
    q = log_put_u16(q, s_cfg.line_recover_frames);
    q = log_put_u16(q, s_cfg.spd_min_cm_s);
    q = log_put_u16(q, s_cfg.spd_accel_step);
    q = log_put_u16(q, s_cfg.stall_tick_confirm);
    q = log_put_u16(q, s_cfg.stall_enable_tick);
    q = log_put_u32(q, 0u);
    q = log_put_u16(q, 0u);

    crc = log_crc16(p, (uint16)(LOG_HEADER_BYTES - 2u));
    (void)log_put_u16(q, crc);
}

/* =====================================================================
 * 接口实现
 * ===================================================================== */
void log_init(void)
{
    s_initialized = 1u;
    s_sink = 0;
    log_session_reset();
}

void log_session_reset(void)
{
    s_smp_head = 0u;
    s_smp_count = 0u;
    s_ev_head = 0u;
    s_ev_count = 0u;
    s_frozen = 0u;
    s_dump_smp_start = 0u;
    s_dump_ev_start = 0u;
    s_dump_smp_count = 0u;
    s_dump_ev_count = 0u;
    s_dump_total = 0u;
    s_dump_pos = 0u;
    s_frozen_tick = 0u;
    log_capture_cfg();
}

void log_set_tx_sink(LogTxSink_t sink)
{
    s_sink = sink;
}

void log_sample_10ms(const LogSample_t *s)
{
    uint8 *p = 0;

    if ((s_initialized == 0u) || (s_frozen != 0u) || (s == 0)) {
        return;
    }
    p = &s_sample_ring[s_smp_head][0];
    log_pack_sample(s, p);
    s_smp_head = (uint16)((s_smp_head + 1u) & (LOG_RING_N - 1u));
    if (s_smp_count < (uint16)LOG_RING_N) {
        s_smp_count++;
    }
}

void log_event(uint8 code, uint8 arg0, uint16 arg1)
{
    uint8  *p = 0;
    uint32 tick = 0u;

    if ((s_initialized == 0u) || (s_frozen != 0u)) {
        return;
    }
    tick = control_now_tick();
    p = &s_event_ring[s_ev_head][0];
    log_pack_event(tick, code, arg0, arg1, p);
    s_ev_head = (uint16)((s_ev_head + 1u) & (LOG_EVENT_N - 1u));
    if (s_ev_count < (uint16)LOG_EVENT_N) {
        s_ev_count++;
    }
}

void log_freeze(void)
{
    if ((s_initialized == 0u) || (s_frozen != 0u)) {
        return;
    }
    s_frozen = 1u;
    s_dump_smp_count = s_smp_count;
    s_dump_ev_count = s_ev_count;
    s_dump_smp_start = (uint16)((s_smp_head + (uint16)LOG_RING_N - s_smp_count)
                                & (LOG_RING_N - 1u));
    s_dump_ev_start = (uint16)((s_ev_head + (uint16)LOG_EVENT_N - s_ev_count)
                               & (LOG_EVENT_N - 1u));
    s_dump_total = (uint16)(1u + s_dump_ev_count + s_dump_smp_count);
    s_dump_pos = 0u;
    s_frozen_tick = control_now_tick();
}

uint8 log_dump_step(void)
{
    CarState_e st = CAR_IDLE;
    uint8  *p = 0;
    uint8   type = 0u;
    uint16  payload_len = 0u;
    uint16  crc = 0u;
    uint16  idx = 0u;
    uint16  ring_i = 0u;
    uint16  i = 0u;
    uint16  total_len = 0u;

    if ((s_initialized == 0u) || (s_frozen == 0u)) {
        return 0u;
    }
    if (s_dump_pos >= s_dump_total) {
        return 0u;
    }
    if (s_sink == 0) {
        return 0u;
    }

    /* 仅停稳态且双轮 PWM=0 时允许转储（AGENTS 一-12 安全精神） */
    st = stop_mgr_state();
    if ((st != CAR_STOPPED) && (st != CAR_FAULT)) {
        return 0u;
    }
    if (motor_pwm_all_zero() == 0u) {
        return 0u;
    }

    p = &s_tx_buf[LOG_FRAME_HDR_BYTES];
    if (s_dump_pos == 0u) {
        type = (uint8)LOG_REC_TYPE_HEADER;
        payload_len = (uint16)LOG_HEADER_BYTES;
        log_build_header_payload(p);
    } else if (s_dump_pos <= s_dump_ev_count) {
        type = (uint8)LOG_REC_TYPE_EVENT;
        payload_len = (uint16)LOG_EVENT_BYTES;
        idx = (uint16)(s_dump_pos - 1u);
        ring_i = (uint16)((s_dump_ev_start + idx) & (LOG_EVENT_N - 1u));
        for (i = 0u; i < (uint16)LOG_EVENT_BYTES; i++) {
            p[i] = s_event_ring[ring_i][i];
        }
    } else {
        type = (uint8)LOG_REC_TYPE_SAMPLE;
        payload_len = (uint16)LOG_SAMPLE_BYTES;
        idx = (uint16)(s_dump_pos - 1u - s_dump_ev_count);
        ring_i = (uint16)((s_dump_smp_start + idx) & (LOG_RING_N - 1u));
        for (i = 0u; i < (uint16)LOG_SAMPLE_BYTES; i++) {
            p[i] = s_sample_ring[ring_i][i];
        }
    }

    s_tx_buf[0] = (uint8)LOG_SOF0;
    s_tx_buf[1] = (uint8)LOG_SOF1;
    s_tx_buf[2] = type;
    s_tx_buf[3] = (uint8)payload_len;
    crc = log_crc16(&s_tx_buf[2], (uint16)(payload_len + 2u));
    s_tx_buf[LOG_FRAME_HDR_BYTES + payload_len] = (uint8)(crc & 0xFFu);
    s_tx_buf[LOG_FRAME_HDR_BYTES + payload_len + 1u] = (uint8)((crc >> 8) & 0xFFu);
    total_len = (uint16)(payload_len + LOG_FRAME_OVERHEAD);

    /* 发送出口反压：sink 未消费则本帧不前进，下个 10ms 再试 */
    if (s_sink(s_tx_buf, total_len) == 0u) {
        return 1u;
    }
    s_dump_pos++;
    if (s_dump_pos < s_dump_total) {
        return 1u;
    }
    return 0u;
}

uint8 log_available(void)
{
    if ((s_initialized != 0u) && (s_frozen != 0u) && (s_sink != 0)
        && (s_dump_pos < s_dump_total)) {
        return 1u;
    }
    return 0u;
}

#else

/* DBG_LOG_EN=0：整个模块编译为空（仅保留合法翻译单元） */
typedef int blackbox_disabled_t;

#endif /* DBG_LOG_EN */
