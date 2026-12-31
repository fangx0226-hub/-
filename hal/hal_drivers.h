/**
 * @file    hal_drivers.h
 * @brief   L1 硬件驱动抽象层统一接口契约（唯一允许碰寄存器的层）
 * @layer   L1 hal
 *
 * 中断优先级表（AGENTS 接口约定，高→低）：
 *   1. FIFO 场中断（P3.3 VSY）—— 锁存整帧：仅复位 WRST/置 WEN 时窗/置帧标志
 *   2. 系统 10ms tick          —— 仅置调度标志
 *   3. UART 收发               —— 仅数据搬运（严禁阻塞，GND2 UART 延时 0.4s 实证）
 *
 * 层规则：本层只被 L2/L4/app 经调度器向下调用，禁止调用任何上层接口。
 * C89 纪律：所有实现局部变量置于块顶；ISR 内禁止浮点/遍历/延时。
 */

#ifndef HAL_DRIVERS_H
#define HAL_DRIVERS_H

#include "app_types.h"
#include "hal_config.h"

/* =====================================================================
 * 零、系统时钟与 10ms 节拍（逐飞库绑定）
 * ===================================================================== */
void system_clock_init(void);          /* clock_init(SYSTEM_CLOCK_96M) */
/* 挂接 10ms PIT tick：handler 为 scheduler_tick_isr（ISR 只置标志） */
void system_tick_init(void (*handler)(void));
/* 调试串口发送（黑匣子转储用）：1=已消费可继续下一帧，0=未发送（反压重试）。
 * TODO(LOCK): 调试串口引脚/波特率未锁定；当前空实现返回 0，锁定后接非阻塞 UART。 */
uint8 debug_uart_send_bytes(const uint8 *data, uint16 len);

/* =====================================================================
 * 一、camera_drv —— 逐飞总钻风 MT9V034（AL422B FIFO 帧缓存）驱动
 *   数据流：逐飞库 zf_device_mt9v03x 完成 IIC 配置 + 场中断/DMA 锁存整帧
 *   → 主循环(vision 层)逐行读取并同步二值化写入 2.88KB 位图。
 *   说明：官方驱动 DMA 目的缓冲 mt9v03x_image（188x120，XRAM）由逐飞库
 *   持有；本工程不再复制第二份灰度缓冲，二值化后即释放到流式行。
 * ===================================================================== */
void   camera_init(void);              /* 逐飞库 mt9v03x_init（IIC+FIFO+DMA） */
uint8  camera_frame_locked(void);      /* 1=新帧已完成待读出 */
void   camera_frame_ack(void);         /* 帧被消费后清完成标志（主循环调用） */
void   camera_fifo_rewind(void);       /* 复位行游标至帧首（数据已在帧缓冲） */
/* 批量行读出：拷贝当前行 len 字节写入 row_buf，游标前进一行
 * （单行 188B 量级；row_buf 由调用方提供，本层不驻留额外灰度行）。 */
void   camera_fifo_read_row(uint8 *row_buf, uint16 len);
uint32 camera_frame_id(void);          /* 已锁存帧计数（帧号一致性校验） */

/* =====================================================================
 * 二、motor_drv —— DRV8701E 双电机驱动（EN=PWM, PH=DIR）
 *   主板 H19 主用口（P7.4~P7.7）经驱动板 SN74HC125 缓冲后接 DRV8701E；
 *   nSLEEP 由驱动板 SW1 物理开关控制，MCU 无权操作 → 停车安全锁为软件义务。
 *   换向保护：方向切换前先输出若干周期 PWM=0（防直通冲击）。
 * ===================================================================== */
void  motor_init(void);                /* PWM/DIR 引脚初始化，初始即锁定 PWM=0 */
void  motor_set(int16 l_duty, int16 r_duty); /* 正=前进 负=倒转；内部分解 EN/PH */
#if (TEST_MODE_POWERED != 0)
void  motor_unlock(void);              /* 解除停车锁（仅动力模式生成，仅 outlet.c 调用） */
#endif
void  motor_stop_lock(void);           /* 强制双轮 PWM=0 并锁存（停车安全锁） */
void  motor_emergency_zero(void);      /* ISR 安全：直接写寄存器清零 PWM 占空比 */
uint8 motor_pwm_all_zero(void);        /* 1=双轮当前 PWM 均为 0（IAP 前置校验） */

/* =====================================================================
 * 三、encoder_drv —— 左右轮编码器（PWMC 左轮 / PWMA 右轮硬件正交解码）
 *   read_clear：读取本周期增量并清零（10ms 域由调度层调用一次）。
 *   单位：脉冲计数（逐飞库已四倍频右移两位，禁止再除 4；
 *   速度换算常数在 wheel_pi 的 enc_pulse_per_cm 中标定）。
 * ===================================================================== */
void encoder_init(void);
void encoder_read_clear(int16 *enc_l, int16 *enc_r);

/* =====================================================================
 * 四、servo_drv —— 舵机硬件 PWM
 * ===================================================================== */
void servo_init(void);                 /* 硬件 PWM 通道初始化，输出中位 */
void servo_set_pulse(uint16 pulse_us); /* 写脉宽（机械限位内，servo_drv 内钳位） */

/* =====================================================================
 * 五、imu_drv —— IMU660RA 姿态/角速度（坡道判定输入，一-6）
 * ===================================================================== */
void  imu_init(void);
int16 imu_gyro_y(void);                /* Y 轴角速度原始值（定点，零漂标定后） */

/* =====================================================================
 * 六、flash_param —— STC32G IAP/EEPROM 参数持久化（AGENTS 一-12 IAP 安全锁）
 *   前置校验（Phase 1 Review 修订项 2，放宽自 CAR_STOPPED 单态）：
 *     state != CAR_RUNNING  且  motor_pwm_all_zero() == 1
 *   → 允许开机 CAR_IDLE 加载、CAR_CONFIG/CAR_STOPPED 保存；
 *   任一不满足立即返回错误码拒绝执行（禁止静默延后重试）。
 * ===================================================================== */
#define FLASH_PARAM_OK               0u
#define FLASH_PARAM_ERR_NOT_STOPPED  1u   /* 运行态或 PWM≠0，拒绝执行 */
#define FLASH_PARAM_ERR_CRC          2u   /* magic/crc 校验失败 */
#define FLASH_PARAM_ERR_PROG         3u   /* IAP 编程失败 */

uint8 flash_param_save(CarState_e state);  /* g_param 整体写入独立扇区（含 CRC） */
uint8 flash_param_load(CarState_e state);  /* flash → g_param（失败由调用者回退默认值） */

/* =====================================================================
 * 七、ui_drv —— 按键/LED/蜂鸣/拨码开关（调参与现场诊断）
 * ===================================================================== */
void   ui_init(void);
void   ui_10ms(void);                 /* 10ms 非阻塞节拍：蜂鸣计时+按键消抖
                                          （Phase 1 Review 修订项 4，
                                           scheduler 每 10ms 无条件调用） */
void   ui_buzzer_beep(uint8 times);    /* 事件提示（过十字 1/障碍 2/出环 3，非阻塞） */
void   ui_led_set(uint8 mask);         /* LED 状态位图 */
uint8  ui_switch_read(void);           /* 2 位拨码 SW1（bit0=PB.0, bit1=PB.1，1=合上） */
uint8  ui_key_read(void);              /* 消抖后键值位图：bit0~3=KEY1~KEY4 */
uint8  ui_boot_key_released(void);     /* 1=上电后所有键连续释放 ≥5 tick，首次按键事件已允许 */

#endif /* HAL_DRIVERS_H */