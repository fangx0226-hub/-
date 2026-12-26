/**
 * @file    camera_drv.c
 * @brief   L1 逐飞总钻风 MT9V034 摄像头驱动适配（AL422B FIFO 帧缓存）
 * @layer   L1 hal
 *
 * 绑定说明（Phase 4 硬件锁定）：
 *   - 型号：逐飞科技 总钻风 MT9V034（MT9V03X 灰度，原生 188x120）
 *   - 配置：IIC（SCL=PB.6 / SDA=PB.7）由逐飞库 mt9v03x_sccb_init 完成
 *   - 采集：逐飞库 zf_device_mt9v03x + mt9v03x_dma.LIB 完成场中断/FIFO/
 *     DMA 整帧采集，FIFO 引脚与 hal_config.h 完全一致（2026-12-25 主板）：
 *     VSY=P3.3(J1.5), RCK=P3.7(U2.20), WE=P4.1(经 U3 NAND 与 HREF 合成),
 *     WRST=P7.3(U2.8), OE=P7.2(U2.22), RRST=P4.3(U2.21), D=P2.0~7(U2.DO)
 *   - 帧缓冲：mt9v03x_image[120][188] 位于 XRAM（STC32G144K246 XRAM 128KB，
 *     逐飞官方驱动固有约束）；本工程 vision 层在该帧完成后立即逐行读取并
 *     二值化为 2.88KB 位图，不再复制第二份灰度缓冲。
 *
 * 接口契约保持 camera_drv 原形（frame_locked/ack/rewind/read_row/frame_id），
 * vision.c 无需感知底层由 FIFO 直读改为逐飞库 DMA 帧缓冲。
 *
 * ISR 纪律（AGENTS 二-2）：本文件不注册自己的中断；场中断/DMA 中断由
 *   逐飞库 .LIB 内部处理，仅置完成标志。
 */

#include "hal_drivers.h"
#include "zf_device_mt9v03x.h"

/* =====================================================================
 * 内部状态
 * ===================================================================== */
static volatile uint8  s_frame_locked = 0;   /* 1=新帧完整待消费 */
static volatile uint32 s_lock_cnt = 0;       /* 已锁存帧计数（帧号来源） */
static uint8 s_row_cursor = 0;               /* 行读出游标 */
static uint8 s_init_ok = 0;                  /* 摄像头初始化成功标志 */

/* =====================================================================
 * 初始化
 * ===================================================================== */
void camera_init(void)
{
    s_frame_locked = 0;
    s_lock_cnt = 0;
    s_row_cursor = 0;
    s_init_ok = 0;

    mt9v03x_finish_flag = 0;
    /* 逐飞库初始化：IIC 配置 + FIFO/DMA/VSY 中断（PB.6/PB.7 + P2/P3/P4/P7）
     * 返回 0 成功；失败（未接/供电异常）时保持锁定 0，不影响停车安全锁 */
    if (mt9v03x_init() == 0u) {
        s_init_ok = 1u;
    }
}

/* =====================================================================
 * 帧锁存查询/确认
 * ===================================================================== */
uint8 camera_frame_locked(void)
{
    if (s_init_ok == 0u) {
        return 0u;
    }
    if (mt9v03x_finish_flag != 0u) {
        if (s_frame_locked == 0u) {
            s_lock_cnt++;
            s_frame_locked = 1u;
            s_row_cursor = 0u;
        }
    }
    return s_frame_locked;
}

void camera_frame_ack(void)
{
    /* 消费完成（或弃帧）：清逐飞库完成标志 + 本地锁存，允许下一帧 */
    mt9v03x_finish_flag = 0u;
    s_row_cursor = 0u;
    s_frame_locked = 0u;
}

uint32 camera_frame_id(void)
{
    return s_lock_cnt;
}

/* =====================================================================
 * 行读出接口（数据已在 mt9v03x_image 帧缓冲，按行拷贝）
 * ===================================================================== */
void camera_fifo_rewind(void)
{
    s_row_cursor = 0u;
}

void camera_fifo_read_row(uint8 *row_buf, uint16 len)
{
    uint16 i = 0;
    uint8 row = 0;

    if (row_buf == 0) {
        return;
    }
    row = s_row_cursor;
    if (row >= (uint8)IMG_H) {
        row = (uint8)(IMG_H - 1);
    }
    if (len > (uint16)IMG_W) {
        len = (uint16)IMG_W;
    }
    for (i = 0; i < len; i++) {
        row_buf[i] = mt9v03x_image[row][i];
    }
    if (s_row_cursor < (uint8)IMG_H) {
        s_row_cursor++;
    }
}
