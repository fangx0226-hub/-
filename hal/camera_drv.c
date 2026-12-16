/**
 * @file    camera_drv.c
 * @brief   L1 AL422B(U8) 帧缓存驱动实现（场中断锁存 + 读出时序）
 * @layer   L1 hal
 *
 * 采集链路（AGENTS 接口约定）：
 *   场中断(VSY) → WRST 复位写指针 → WEN 时窗开启写使能（锁存整帧）
 *   → 主循环 vision 层按需：RRST 复位读指针 → RCK 时序行批量读出。
 *   原始灰度仅在 FIFO→行缓冲流通，禁止驻留 MCU RAM。
 *
 * ISR 纪律（AGENTS 二-2）：VSY 中断只做"复位写指针+开写窗+置帧标志"，
 *   无阻塞/浮点/遍历；WEN 关窗由场消隐结束的第二次跳变或读帧时关闭。
 *
 * 逐飞库对接：逐飞 STC32G144K246 开源库 GPIO/外部中断 API 以
 *   zf_driver_gpio / zf_driver_exti 风格调用；实车接入时通道号以
 *   hal_config.h 宏为准，本文所有引脚访问经引脚宏间接引用。
 */

#include "hal_drivers.h"

/* =====================================================================
 * 内部状态
 * ===================================================================== */
static volatile uint8  s_frame_locked = 0;   /* 1=整帧已锁存待读出（ISR 置位/主循环清） */
static volatile uint32 s_lock_cnt = 0;       /* 已锁存帧计数（帧号来源） */

/* =====================================================================
 * VSY 场中断服务（挂接外部中断向量，逐飞库 exti 通道 Phase 2 实车绑定）
 *   职责：①WRST 复位写指针 ②开 WEN 写窗 ③置帧锁存标志。
 *   注：WEN 关窗在读出前由 rewind 统一处理（单边沿方案），
 *   实车若采用双沿（场同步+行窗）方案则本 ISR 仅置标志。
 * ===================================================================== */
void camera_vsy_isr(void)   /* 逐飞库 exti 回调挂接目标 */
{
    /* ① 复位 FIFO 写指针（WRST 低有效，脉冲后释放） */
    CAM_WRST_PORT &= ~(1u << CAM_WRST_BIT);
    CAM_WRST_PORT |= (1u << CAM_WRST_BIT);

    /* ② 开写使能（WEN 高有效，允许本帧数据写入 FIFO） */
    CAM_WEN_PORT |= (1u << CAM_WEN_BIT);

    /* ③ 置帧锁存标志 + 帧计数（仅写寄存器/置标志，无重活） */
    s_lock_cnt++;
    s_frame_locked = 1;
}

/* =====================================================================
 * 初始化
 * ===================================================================== */
void camera_init(void)
{
    /* 数据口 P2.0~P7 准双向输入模式（逐飞库 gpio_init(dir=input)） */
    /* 场中断 P3.3 外部中断使能（下降沿触发，逐飞库 exti_init） */
    /* WEN/WRST/RCK/RRST/OE 控制口推挽输出，初始安全态： */
    CAM_WEN_PORT &= ~(1u << CAM_WEN_BIT);    /* WEN=0 禁止写入 */
    CAM_WRST_PORT |= (1u << CAM_WRST_BIT);   /* WRST=1 释放 */
    CAM_RCK_PORT |= (1u << CAM_RCK_BIT);     /* RCK=1 静止 */
    CAM_RRST_PORT |= (1u << CAM_RRST_BIT);   /* RRST=1 释放 */
    CAM_OE_PORT |= (1u << CAM_OE_BIT);       /* OE=1 禁止输出（低有效） */

    s_frame_locked = 0;
    s_lock_cnt = 0;

    /* 摄像头配置接口：逐飞 总钻风 MT9V034（仅支持 IIC，PB.6=SCL/PB.7=SDA）
     * TODO(LOCK): 逐飞库 zf_device_mt9v03x 驱动接入时绑定 IIC 时序与
     * 图像参数配置（曝光/帧率/增益），当前由 hal_config.h CAM_CFG_* 占位。 */
}

/* =====================================================================
 * 帧锁存查询/确认
 * ===================================================================== */
uint8 camera_frame_locked(void)
{
    return (uint8)s_frame_locked;
}

void camera_frame_ack(void)
{
    /* 读出完成（或弃帧）：关写窗 + 清锁存标志，允许下一场锁存 */
    CAM_WEN_PORT &= ~(1u << CAM_WEN_BIT);
    s_frame_locked = 0;
}

uint32 camera_frame_id(void)
{
    return s_lock_cnt;
}

/* =====================================================================
 * 读出时序
 *   rewind：RRST 复位读指针至帧首（读出前调用一次）
 *   read_row：RCK 时序连读 len 字节（行批量，降低函数调用开销）
 * ===================================================================== */
void camera_fifo_rewind(void)
{
    /* OE 使能（低有效）→ RRST 复位读指针（低有效脉冲）→ RRST 释放 */
    CAM_OE_PORT &= ~(1u << CAM_OE_BIT);
    CAM_RRST_PORT &= ~(1u << CAM_RRST_BIT);
    CAM_RRST_PORT |= (1u << CAM_RRST_BIT);
    /* 注：RRST 释放后首个 RCK 下降沿输出第 1 字节（AL422B 时序） */
}

void camera_fifo_read_row(uint8 *row_buf, uint16 len)
{
    uint16 i = 0;

    for (i = 0; i < len; i++) {
        /* RCK 高→低：FIFO 输出下一字节（AL422B 读时序，逐字节脉冲） */
        CAM_RCK_PORT |= (1u << CAM_RCK_BIT);
        /* 读数据口（准双向口读前需写 1，逐飞库 gpio 读封装） */
        row_buf[i] = (uint8)(CAM_DATA_PORT & 0xFFu);
        CAM_RCK_PORT &= ~(1u << CAM_RCK_BIT);
    }
    /* RCK 恢复静止高电平，等待下一行读出 */
    CAM_RCK_PORT |= (1u << CAM_RCK_BIT);
}