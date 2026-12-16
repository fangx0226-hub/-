/**
 * @file    scheduler.c
 * @brief   调度层（帧域/控制域双域解耦；唯一允许调用各模块周期入口的地方）
 * @layer   app scheduler
 *
 * 并发模型：s_tick_flag 由 ISR 置位、主循环清零消费（volatile 单字节，
 *   8051 系原子访问）；所有任务在主循环上下文顺序执行 → TrackInfo/
 *   位图双缓冲的生产消费无锁协作，ISR 只做锁存/置标志（AGENTS 二-2）。
 *
 * 双域节拍（AGENTS 一-14）：
 *   帧域（~13-15ms，允许波动）：vision_frame_process → perception_frame_process
 *   控制域（固定 10ms）：ui_10ms → perception 输入 → control_10ms → perception 帧龄
 *   停车安全锁内聚于 control_10ms（非 CAR_RUNNING 持续锁 PWM=0 + PI 清零）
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
 *   单入口收敛到 control_10ms()（AGENTS 二-14：控制层编排不下沉调度层）；
 *   时基/里程由 control 10ms 域维护，帧域经 control_tick_cnt()/
 *   control_odom_cm() 透传 L3。
 * ===================================================================== */
static void scheduler_control_10ms(void)
{
    /* 非阻塞 UI 节拍（蜂鸣计时 + 按键消抖，每 10ms 无条件调用） */
    ui_10ms();

    /* IMU 角速度注入 L3（L3 层规则只向下调用 vision，不直接碰 hal） */
    perception_input_imu(imu_gyro_y());

    /* 停车安全锁 + 完整控制链（control_10ms 内部编排，消费最新 TrackInfo） */
    control_10ms(perception_track());

    /* 帧龄维护：连续无新帧达阈值置 TrackInfo.img_stale（丢图保护） */
    perception_10ms(control_tick_cnt());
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
        /* 里程/时基透传 L3（control 10ms 域维护） */
        (void)perception_frame_process(control_odom_cm(), control_tick_cnt());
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
    control_init();                     /* stop_mgr 置 CAR_IDLE */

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

    /* ④ 10ms tick 启动：PIT TIM1 → scheduler_tick_isr（仅置标志） */
    s_tick_flag = 0;
    system_tick_init(scheduler_tick_isr);
}

/* =====================================================================
 * 主循环（帧域/控制域双域协作；永不返回）
 * ===================================================================== */
void scheduler_run(void)
{
    for (;;) {
        /* --- 帧域：图像链（节拍跟随帧率，允许波动） --- */
        if (camera_frame_locked() != 0u) {
            scheduler_frame_task();
        }

        /* --- 控制域：10ms 固定节拍（与帧率解耦，防 D 项漂移） --- */
        if (s_tick_flag != 0u) {
            s_tick_flag = 0u;
            scheduler_control_10ms();
        }

        /* 低优先级域：按键消抖/蜂鸣计时已并入 ui_10ms() 无条件节拍；
         * 本域预留给 OLED 调试刷新（DBG_OLED_EN，AGENTS 二-13 编译开关
         * 隔离，量产编译为空）。 */
    }
}
