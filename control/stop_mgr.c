/**
 * @file    stop_mgr.c
 * @brief   L4 发车/停车/安全状态机（起跑线里程停车、guard 联停、堵转联停）
 * @layer   L4 control
 *
 * 继承 GND22 与培训 5.3/5.4 思想：
 *   - 先处理停止请求，再更新控制输出（培训 5.4.1）：LatchStop 立即锁存
 *   - 图像/中线保护由 guard 提供：hold 由 control 消费，fault/stop_latched
 *     在本状态机转化为 CAR_FAULT / CAR_STOPPED
 *   - 起跑线：识别 ELEM_STARTLINE 后记里程锚点，滑行 startline_stop_dist_cm 停车
 *   - 堵转：wheel_pi 独立判定或 outlet 同 tick 检查触发 → CAR_FAULT 联停
 *   - 重新识别到线不自动起步：必须按键重新确认发车（培训 5.3.3）
 *
 * 按键约定（ui_drv 一次性键值位图，2026-12-25 主板）：
 *   KEY1=PB.2(bit0)：运行态按一下停车；IDLE/STOPPED 按一下发车（需 guard 门控）
 *   KEY2=PB.3(bit1)：独立停车键
 *   KEY3=PB.4(bit2)：故障显式复位键（仅 CAR_FAULT 下将状态复位到 CAR_IDLE，
 *                    并清除 guard 故障与出口看门狗锁存；之后需再按 KEY1 发车）
 *   KEY4=P3.2(bit3)：保留
 */

#include "control.h"
#include "control_internal.h"
#include "guard.h"
#include "outlet.h"
#include "blackbox.h"
#include "hal_drivers.h"

#define KEY_START_VALUE   1u
#define KEY_STOP_VALUE    2u
#define KEY_RESET_VALUE   4u

/* =====================================================================
 * 内部状态
 * ===================================================================== */
static CarState_e s_state = CAR_IDLE;
static uint32 s_run_start_tick = 0u;    /* 进入 RUNNING 时的硬件 tick */
static uint8  s_stop_reason = (uint8)STOP_REASON_NONE;
static uint8  s_startline_armed = 0u;   /* 起跑线里程锚点已记录 */
static int32  s_startline_anchor_cm = 0;

/* =====================================================================
 * 内部工具
 * ===================================================================== */
static void stop_mgr_clear_runtime(void)
{
    s_run_start_tick = control_now_tick();
    s_startline_armed = 0u;
    s_startline_anchor_cm = 0;
}

/* =====================================================================
 * 接口实现
 * ===================================================================== */
void stop_mgr_init(void)
{
    s_state = CAR_IDLE;
    s_stop_reason = (uint8)STOP_REASON_NONE;
    stop_mgr_clear_runtime();
}

void stop_mgr_reset(void)
{
    s_state = CAR_IDLE;
    s_stop_reason = (uint8)STOP_REASON_NONE;
    stop_mgr_clear_runtime();
}

CarState_e stop_mgr_state(void)
{
    return s_state;
}

uint8 stop_mgr_reason(void)
{
    return s_stop_reason;
}

uint32 stop_mgr_run_ticks(void)
{
    if (s_state != CAR_RUNNING) {
        return 0u;
    }
    /* 无符号差值：硬件 tick 回绕安全 */
    return (uint32)(control_now_tick() - s_run_start_tick);
}

void stop_mgr_force_fault(uint8 reason)
{
    if (s_state == CAR_RUNNING) {
        s_state = CAR_FAULT;
        s_stop_reason = reason;
    }
}

void stop_mgr_10ms(int16 enc_l, int16 enc_r,
                   const TrackInfo_t *track, int32 odom_cm)
{
    uint8 key = 0u;
    uint32 now_tick = 0u;

    (void)enc_l;
    (void)enc_r;

    now_tick = control_now_tick();
    key = ui_key_read();

    /* ---- ① 故障态：仅 KEY3 显式复位到 IDLE，KEY1 禁止直接发车 ---- */
    if (s_state == CAR_FAULT) {
        if (key == KEY_RESET_VALUE) {
#if (DBG_LOG_EN != 0)
            log_event(LOG_EVT_KEY_RESET, 0u, 0u);
#endif
            s_state = CAR_IDLE;
            s_stop_reason = (uint8)STOP_REASON_NONE;
            guard_clear_fault();
            outlet_clear_fault();
            stop_mgr_clear_runtime();
        }
        return;
    }

    /* ---- ② 停止请求优先于一切控制更新 ---- */
    if ((key == KEY_STOP_VALUE)
        || ((key == KEY_START_VALUE) && (s_state == CAR_RUNNING))) {
        if (s_state == CAR_RUNNING) {
            s_state = CAR_STOPPED;
            s_stop_reason = (uint8)STOP_REASON_KEY_STOP;
        }
        return;
    }

    /* ---- ③ 发车：IDLE/STOPPED 必须通过上电释放锁存与 guard 门控 ---- */
    if (key == KEY_START_VALUE) {
        if (((s_state == CAR_IDLE) || (s_state == CAR_STOPPED))
            && (ui_boot_key_released() != 0u)
            && (guard_arm_ok(now_tick, track) != 0u)) {
            s_state = CAR_RUNNING;
            s_stop_reason = (uint8)STOP_REASON_NONE;
            stop_mgr_clear_runtime();
        }
        return;
    }

    if (s_state != CAR_RUNNING) {
        return;
    }

    /* ---- ④ 运行态安全监视：出口看门狗 / guard 硬故障 / guard 锁存停车 ---- */
    if (outlet_watchdog_tripped() != 0u) {
        s_state = CAR_FAULT;
        s_stop_reason = (uint8)STOP_REASON_OUTLET_WDOG;
        return;
    }
    if (guard_fault() != 0u) {
        s_state = CAR_FAULT;
        s_stop_reason = guard_reason();
        return;
    }
    if (guard_stop_latched() != 0u) {
        s_state = CAR_STOPPED;
        s_stop_reason = guard_reason();
        return;
    }

    /* ---- ⑤ 起跑线：里程窗滑行停车 ---- */
    if ((track != 0) && (track->elem == (uint8)ELEM_STARTLINE)) {
        if (s_startline_armed == 0u) {
            s_startline_armed = 1u;
            s_startline_anchor_cm = odom_cm;
        }
    }
    if (s_startline_armed != 0u) {
        if ((odom_cm - s_startline_anchor_cm) >= (int32)g_param.startline_stop_dist_cm) {
            s_state = CAR_STOPPED;
            s_stop_reason = (uint8)STOP_REASON_STARTLINE_DONE;
            return;
        }
    }

    /* ---- ⑥ 堵转联停：任一轮堵转 → CAR_FAULT ---- */
    if (wheel_pi_stall_any() != 0u) {
        s_state = CAR_FAULT;
        s_stop_reason = (uint8)STOP_REASON_STALL;
        return;
    }
}
