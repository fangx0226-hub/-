/**
 * @file    scheduler.c
 * @brief   调度骨架（Phase 1：展示双域解耦框架与停车安全锁调用链）
 * @layer   app scheduler
 *
 * Phase 1 状态：仅骨架。control 子模块函数体由 Phase 2 下发实现，
 *   本文件调用链即为最终形态契约（Review 通过后不改变结构）。
 *
 * 并发模型：s_tick_flag 由 ISR 置位、主循环清零消费（volatile 单字节，
 *   8051 系原子访问）；所有任务在主循环上下文顺序执行 → TrackInfo/
 *   位图双缓冲的生产消费无锁协作，ISR 只做锁存/置标志（AGENTS 二-2）。
 */

#include "scheduler.h"
#include "app_types.h"
#include "hal_drivers.h"
#include "vision.h"
#include "perception.h"
#include "control.h"

/* =====================================================================
 * 内部状态
 * ===================================================================== */
static volatile uint8 s_tick_flag = 0;   /* 10ms 节拍标志（ISR 置位） */
static uint32 s_tick_cnt = 0;            /* 系统 tick 计数（时基，透传 L3） */
static int32  s_odom_cm = 0;             /* 编码器累计总里程，cm（透传 L3） */

/* =====================================================================
 * ISR 入口：挂接于 10ms 硬件定时器中断向量（逐飞库通道 Phase 2 绑定）
 *   严格遵守：只置标志，无阻塞/浮点/遍历（AGENTS 二-2）。
 * ===================================================================== */
void scheduler_tick_isr(void)
{
    s_tick_flag = 1;
}

/* =====================================================================
 * 控制域（10ms 固定节拍，与图像帧率解耦）
 *   Phase 1 骨架版：为 Review 可见性展开调用链；
 *   Phase 2 本函数体收敛为 control_10ms() 单入口（AGENTS 二-14：
 *   层间只经调度器调用，控制层内部编排不下沉到调度层）。
 * ===================================================================== */
static void scheduler_control_10ms(void)
{
    CarState_e st;
    int16 enc_l = 0;
    int16 enc_r = 0;

    st = stop_mgr_state();

    /* 里程与时基维护（10ms 域累计，帧域透传 L3；正向前累加，
     * 只前进不回退，与元素状态机距离锚点语义一致） */
    s_tick_cnt++;
    if (st == CAR_RUNNING) {
        encoder_read_clear(&enc_l, &enc_r);
        /* 里程换算：脉冲→cm 常数实车标定后进 param（Phase 2 TODO 标定） */
        s_odom_cm += (int32)(enc_l + enc_r) / 2;
    }

    /* 非阻塞 UI 节拍（蜂鸣计时+按键消抖，每 10ms 无条件调用） */
    ui_10ms();

    if (st == CAR_RUNNING) {
        /* --- 运行态：完整控制链，消费最新就绪 TrackInfo --- */
        stop_mgr_10ms(enc_l, enc_r);                    /* 安全/计时停车 */
        speed_planner_10ms(perception_track());         /* 优先级链+历史预减速 */
        steer_ctrl_10ms(perception_track());            /* 动态前瞻+限幅链 PD */
        diff_ctrl_10ms(perception_track());             /* 外环差速 Δv */
        wheel_pi_10ms();                                /* 双轮独立 PI 输出 */
        return;
    }

    /* --- 停车安全锁（CAR_IDLE / CAR_CONFIG / CAR_STOPPED / CAR_FAULT）---
     * 依据 AGENTS 一-13：nSLEEP 由驱动板 S1 物理开关控制（MCU 无权），
     * 调试期间 S1 未合 → 电机无输出反馈 → 若 PI 继续积分将饱和，
     * 发车瞬间暴冲。故非运行态下每个 10ms tick 持续执行：
     *   ① motor_stop_lock：L1 强制锁定双轮 PWM=0
     *   ② wheel_pi_reset：L4 双轮 PI 积分清零（持续清零，防累积）
     *   ③ 舵机回中位（防发车前打角异常） */
    motor_stop_lock();
    wheel_pi_reset();
    servo_set_pulse(g_param.servo_center_us);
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
    if (ret != 0) {
        /* 里程/时基透传 L3（Phase 1 Review 修订项 3） */
        (void)perception_frame_process(s_odom_cm, s_tick_cnt);
    }
    camera_frame_ack();                 /* 清锁存标志（含 ret==0 的弃帧） */
}

/* =====================================================================
 * 初始化（安全优先次序，禁止调换）
 * ===================================================================== */
void scheduler_init(void)
{
    uint8 flash_ret = FLASH_PARAM_ERR_PROG;

    /* ① 停车安全锁先于一切（上电即锁电机 + PI 积分清零） */
    motor_init();                       /* 初始即 PWM=0 */
    motor_stop_lock();
    control_init();                     /* stop_mgr 置 CAR_IDLE */

    /* ② 参数加载：init 阶段必为 CAR_IDLE 停车态，满足 IAP 前置校验
     *    （AGENTS 一-12：Flash 读写仅允许完全停车 + PWM=0） */
    flash_ret = flash_param_load(stop_mgr_state());
    if (flash_ret != FLASH_PARAM_OK) {
        param_default_load();           /* 校验失败回退默认参数 */
    }

    /* ③ 感知与控制链初始化（层序：L2 → L3 → L4） */
    servo_init();
    encoder_init();
    imu_init();
    ui_init();
    vision_init();
    perception_init();
    control_reset();                    /* 发车前全模块复位 */

    /* ④ 10ms tick 启动（逐飞库定时器通道 Phase 2 绑定后使能） */
    s_tick_flag = 0;
}

/* =====================================================================
 * 主循环（帧域/控制域双域协作；永不返回）
 * ===================================================================== */
void scheduler_run(void)
{
    for (;;) {
        /* --- 帧域：图像链（节拍跟随帧率，允许波动） --- */
        if (camera_frame_locked() != 0) {
            scheduler_frame_task();
        }

        /* --- 控制域：10ms 固定节拍（与帧率解耦，防 D 项漂移） --- */
        if (s_tick_flag != 0) {
            s_tick_flag = 0;
            scheduler_control_10ms();
        }

        /* 低优先级域：按键消抖/蜂鸣计时已并入 ui_10ms() 无条件节拍；
         * 本域预留给 OLED 调试刷新（DBG_OLED_EN，AGENTS 二-13 编译开关
         * 隔离，量产编译为空）。 */
    }
}