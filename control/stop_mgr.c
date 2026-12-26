/**
 * @file    stop_mgr.c
 * @brief   L4 发车/停车/安全状态机（含起跑线里程停车、失线/停帧停车、堵转联停）
 * @layer   L4 control
 *
 * 继承 GND22 与培训 5.3/5.4 思想：
 *   - 先处理停止请求，再更新控制输出（培训 5.4.1）：LatchStop 立即锁存
 *   - 帧龄失效：连续无有效新帧达 lost_stop_tick 强制停车（培训 5.3.1）
 *   - 起跑线：识别 ELEM_STARTLINE 后记里程锚点，滑行 startline_stop_dist_cm 停车
 *   - 堵转：wheel_pi 独立判定触发后本轮直接进入 CAR_FAULT 联停
 *   - 重新识别到线不自动起步：必须按键重新确认发车（培训 5.3.3）
 *
 * 按键约定（ui_drv 一次性键值位图，2026-12-25 主板）：
 *   KEY_START = 1（KEY1=PB.2）：停车/故障态按一下发车（显式确认）；
 *                  运行态再按一下即停车（单键自锁开关语义）
 *   KEY_STOP  = 2（KEY2=PB.3）：独立停车键
 */

#include "control.h"
#include "control_internal.h"
#include "hal_drivers.h"

#define KEY_START_VALUE   1u
#define KEY_STOP_VALUE    2u

/* =====================================================================
 * 内部状态
 * ===================================================================== */
static CarState_e s_state = CAR_IDLE;
static uint32 s_run_ticks = 0u;         /* 发车后 tick 数（0.5s/1s 延时基准） */
static uint16 s_invalid_ticks = 0u;     /* 连续无效帧/丢图 tick 计数 */
static uint8  s_startline_armed = 0u;   /* 起跑线里程锚点已记录 */
static int32  s_startline_anchor_cm = 0;

/* =====================================================================
 * 内部工具
 * ===================================================================== */
static void stop_mgr_clear_runtime(void)
{
    s_run_ticks = 0u;
    s_invalid_ticks = 0u;
    s_startline_armed = 0u;
    s_startline_anchor_cm = 0;
}

/* =====================================================================
 * 接口实现
 * ===================================================================== */
void stop_mgr_init(void)
{
    s_state = CAR_IDLE;
    stop_mgr_clear_runtime();
}

void stop_mgr_reset(void)
{
    s_state = CAR_IDLE;
    stop_mgr_clear_runtime();
}

CarState_e stop_mgr_state(void)
{
    return s_state;
}

void stop_mgr_10ms(int16 enc_l, int16 enc_r,
                   const TrackInfo_t *track, int32 odom_cm)
{
    uint8 key = 0u;
    uint8 track_invalid = 1u;

    (void)enc_l;
    (void)enc_r;

    /* ---- ① 停止/故障请求优先于一切控制更新 ----
     * 单键（KEY1=PB2）约定：停车/故障态按一下发车（显式确认）；
     * 运行态按一下即停车（KEY_STOP=2 保留给独立停车键） */
    key = ui_key_read();
    if ((key == KEY_STOP_VALUE)
        || ((key == KEY_START_VALUE) && (s_state == CAR_RUNNING))) {
        if (s_state == CAR_RUNNING) {
            s_state = CAR_STOPPED;
        }
        return;
    }
    if (key == KEY_START_VALUE) {
        if ((s_state == CAR_IDLE) || (s_state == CAR_STOPPED)
            || (s_state == CAR_FAULT)) {
            /* 发车/故障复位确认：必须显式按键，不在恢复后自动起步 */
            s_state = CAR_RUNNING;
            stop_mgr_clear_runtime();
            return;
        }
    }

    if (s_state != CAR_RUNNING) {
        return;
    }

    /* ---- ② 运行态安全监视 ---- */
    if (s_run_ticks < 0xFFFFFFFFu) {
        s_run_ticks++;
    }

    if (track != 0) {
        if ((track->valid != 0u) && (track->img_stale == 0u)) {
            track_invalid = 0u;
        }
    }
    if (track_invalid != 0u) {
        if (s_invalid_ticks < 65535u) {
            s_invalid_ticks++;
        }
        if (s_invalid_ticks >= g_param.lost_stop_tick) {
            /* 持续丢线/停帧：停车锁定（恢复后不自动起步） */
            s_state = CAR_STOPPED;
            return;
        }
    } else {
        s_invalid_ticks = 0u;
    }

    /* ---- ③ 起跑线：里程窗滑行停车 ---- */
    if ((track != 0) && (track->elem == (uint8)ELEM_STARTLINE)) {
        if (s_startline_armed == 0u) {
            s_startline_armed = 1u;
            s_startline_anchor_cm = odom_cm;
        }
    }
    if (s_startline_armed != 0u) {
        if ((odom_cm - s_startline_anchor_cm) >= (int32)g_param.startline_stop_dist_cm) {
            s_state = CAR_STOPPED;
            return;
        }
    }

    /* ---- ④ 堵转联停：任一轮堵转 → CAR_FAULT ---- */
    if (wheel_pi_stall_any() != 0u) {
        s_state = CAR_FAULT;
        return;
    }
}
