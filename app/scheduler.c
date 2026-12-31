/**
 * @file    scheduler.c
 * @brief   调度层（帧域/控制域双域解耦 + 硬件 tick 时间基准）
 * @layer   app scheduler
 *
 * 并发模型：ISR 递增 s_hw_tick、置 s_tick_flag（调度唤醒），主循环消费。
 *   所有任务在主循环上下文顺序执行 → TrackInfo/位图双缓冲的生产消费无锁协作，
 *   ISR 只做锁存/置标志/写硬件寄存器（AGENTS 二-2）。
 *
 * 时间基准（P0-2）：
 *   s_hw_tick 由 10ms 定时器 ISR 递增，是唯一真实时基；
 *   s_tick_flag 仅作调度唤醒（可被合并），不能作为超时计数基准；
 *   主循环比较 s_hw_tick 与上次服务 tick 记录 missed_tick；
 *   所有子模块超时通过 control_now_tick() 的无符号差值计算。
 *
 * 双域节拍（AGENTS 一-14）：
 *   控制优先：先处理控制 tick，再处理帧任务；
 *   帧域（~13-15ms，允许波动）：vision_frame_process → perception_frame_process
 *   控制域（固定 10ms）：ui_10ms → perception 输入 → control_10ms → perception 帧龄
 *   停车安全锁内聚于 control_10ms（非 CAR_RUNNING 经 outlet_force_zero 锁零）
 */

#include "scheduler.h"
#include "app_types.h"
#include "hal_drivers.h"
#include "vision.h"
#include "perception.h"
#include "control.h"
#include "outlet.h"
#include "blackbox.h"
#include "test_modes.h"

/* =====================================================================
 * 内部状态
 * ===================================================================== */
static volatile uint8  s_tick_flag = 0u;     /* 调度唤醒标志（ISR 置位） */
static volatile uint32 s_hw_tick = 0u;       /* 硬件 10ms tick（ISR 递增） */
static volatile uint32 s_missed_tick = 0u;   /* 被合并/丢失的 tick 计数 */
static uint32 s_last_service_tick = 0u;      /* 上次控制域服务时的硬件 tick */
static uint8  s_service_inited = 0u;         /* 首次服务标志 */

#if (DBG_LOG_EN != 0)
/* 黑匣子转储出口：接 HAL 调试串口；TODO(LOCK) 期间 debug_uart 返回 0（反压） */
static uint8 scheduler_log_tx_sink(const uint8 *data, uint16 len)
{
    return debug_uart_send_bytes(data, len);
}
#endif

/* =====================================================================
 * ISR 入口：挂接于 10ms 硬件定时器中断向量（逐飞库 PIT TIM1）
 *   AGENTS 二-2：只做 tick 计数、看门狗寄存器级急停判断、置调度标志；
 *   禁止阻塞/浮点/遍历/延时。
 * ===================================================================== */
void scheduler_tick_isr(void)
{
    s_hw_tick++;
    outlet_watchdog_isr();
    s_tick_flag = 1u;
}

/* =====================================================================
 * 控制域（10ms 固定节拍，与图像帧率解耦）
 *   单入口收敛到 control_10ms()（AGENTS 二-14：控制层编排不下沉调度层）。
 * ===================================================================== */
static void scheduler_control_10ms(uint32 now_tick)
{
    /* 非阻塞 UI 节拍（蜂鸣计时 + 按键消抖，每 10ms 无条件调用） */
    ui_10ms();

    /* IMU 角速度注入 L3（L3 层规则只向下调用 vision，不直接碰 hal） */
    perception_input_imu(imu_gyro_y());

    /* 停车安全锁 + 完整控制链（control_10ms 内部编排，消费最新 TrackInfo） */
    control_10ms(perception_track(), now_tick);

    /* 测试模式周期钩子（非 SERVO 模式为空操作；SERVO 仅写舵机） */
    test_modes_10ms(now_tick);

    /* 帧龄维护：使用同一硬件 tick 基准的无符号差值 */
    perception_10ms(control_now_tick());

#if (DBG_LOG_EN != 0)
    /* 停稳态分步转储：仅 CAR_STOPPED/CAR_FAULT 且双轮 PWM=0 时每 tick 一步 */
    if (((stop_mgr_state() == CAR_STOPPED) || (stop_mgr_state() == CAR_FAULT))
        && (motor_pwm_all_zero() != 0u)) {
        (void)log_dump_step();
    }
#endif
}

/* =====================================================================
 * 帧域（图像链，周期 ~13-15ms 允许波动）
 *   前置条件：camera_frame_locked()==1（场中断已锁存整帧）。
 *   读出与二值化在 vision_frame_process 内合并完成（AGENTS 接口约定：
 *   禁止 MCU RAM 驻留原始灰度全幅）。
 * ===================================================================== */
static void scheduler_frame_task(void)
{
    uint8 ret = 0;

    ret = vision_frame_process();       /* FIFO 读出 + 同步二值化 → ping-pong */
    if (ret != 0u) {
        /* 里程/时基透传 L3（均为硬件 tick 基准） */
        (void)perception_frame_process(control_odom_cm(), control_now_tick());
    }
    camera_frame_ack();                 /* 清锁存标志（含 ret==0 的弃帧） */
}

/* =====================================================================
 * 初始化（安全优先次序，禁止调换）
 * ===================================================================== */
void scheduler_init(void)
{
    uint8 flash_ret = FLASH_PARAM_ERR_PROG;

    /* ⓪ 系统时钟（逐飞库 96MHz，须先于任何定时/延时/Flash 操作） */
    system_clock_init();

    /* ① 停车安全锁先于一切（上电即锁电机 + PI 积分清零） */
    motor_init();                       /* 初始即 PWM=0 */
    motor_stop_lock();
    control_init();                     /* stop_mgr 置 CAR_IDLE，guard/outlet 初始化 */

    /* ② 参数加载：init 阶段必为 CAR_IDLE 停车态，满足 IAP 前置校验
     *    （AGENTS 一-12：Flash 读写仅允许完全停车 + PWM=0） */
    flash_ret = flash_param_load(stop_mgr_state());
    if (flash_ret != FLASH_PARAM_OK) {
        param_default_load();           /* 校验失败回退默认参数 */
    }

    /* ③ 感知与控制链初始化（层序：L1 → L2 → L3 → L4） */
    servo_init();
    encoder_init();
    imu_init();
    ui_init();
    camera_init();                      /* 逐飞 MT9V03X IIC+FIFO/DMA */
    vision_init();
    perception_init();
    control_reset();                    /* 发车前全模块复位 */

    /* ③-b 黑匣子初始化与启动事件（参数加载结果/版本/测试模式） */
#if (DBG_LOG_EN != 0)
    log_init();
    log_set_tx_sink(scheduler_log_tx_sink);
    log_event(LOG_EVT_BOOT, (uint8)TEST_MODE, (uint16)FW_VERSION_CODE);
    log_event(LOG_EVT_PARAM, flash_ret, g_param.crc16);
#endif
    test_modes_init();

    /* ④ 10ms tick 启动：PIT TIM1 → scheduler_tick_isr（仅置标志 + 计数） */
    s_tick_flag = 0u;
    s_hw_tick = 0u;
    s_missed_tick = 0u;
    s_last_service_tick = 0u;
    s_service_inited = 0u;
    system_tick_init(scheduler_tick_isr);
}

/* =====================================================================
 * 主循环（控制优先，再处理帧任务；控制域以硬件 tick 为时间基准）
 * ===================================================================== */
void scheduler_run(void)
{
    uint32 now_tick = 0u;
    uint32 missed = 0u;

    for (;;) {
        /* 控制优先：先消费 10ms 控制 tick（与图像帧率解耦） */
        if (s_tick_flag != 0u) {
            s_tick_flag = 0u;
            now_tick = s_hw_tick;
            if (s_service_inited == 0u) {
                s_service_inited = 1u;
            } else {
                missed = (uint32)(now_tick - s_last_service_tick);
                if (missed > 1u) {
                    s_missed_tick += (missed - 1u);
                }
            }
            s_last_service_tick = now_tick;
            scheduler_control_10ms(now_tick);
        }

        /* 帧域：图像链（控制 tick 处理完后再做，减少对控制节拍的挤占） */
        if (camera_frame_locked() != 0u) {
            scheduler_frame_task();
        }
    }
}

uint32 scheduler_missed_ticks(void)
{
    return s_missed_tick;
}
