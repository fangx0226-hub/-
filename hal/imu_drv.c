/**
 * @file    imu_drv.c
 * @brief   L1 姿态/角速度驱动实现（已锁定：IMU660RA，硬件 SPI3）
 * @layer   L1 hal
 *
 * 硬件绑定（培训 3.6 / 2026-12-25 主板 U13 模块座 / 逐飞库默认配置）：
 *   - 型号：IMU660RA
 *   - 接口：SPI_3 硬件 SPI，SCLK=P8.7, MOSI=P8.5, MISO=P8.6, CS=P3.4
 *     （U13：1=3V3, 2=GND, 3=P8.7, 4=P8.5, 5=P8.6, 6=P3.4）
 *   - 逐飞库 API：imu660ra_init() / imu660ra_get_gyro() / imu660ra_gyro_y
 *
 * 零漂标定：上电停车态采集 IMU_CALIB_N 次求均值作为零点偏置
 *   （GND22_AUDIT 模块四-8：MPU6050 零漂处理重做）。
 * 坡道判定使用 Y 轴角速度（轴安装方向实车复核后调整读取轴）。
 */

#include "hal_drivers.h"
#include "zf_device_imu660ra.h"

/* 零点标定采样数（上电停车态采集 64 次求均值 → 零点偏置） */
#define IMU_CALIB_N         64u

/* =====================================================================
 * 内部状态
 * ===================================================================== */
static int16  s_gyro_y_raw = 0;     /* 最近一次采样的 Y 轴角速度原始值 */
static int16  s_gyro_y_bias = 0;    /* 零点偏置（标定均值） */
static uint16 s_calib_cnt = 0;      /* 标定进度计数 */
static int32  s_calib_sum = 0;      /* 标定累加和 */
static uint8  s_imu_ok = 0;         /* 1=IMU 初始化成功 */

/* =====================================================================
 * 接口实现
 * ===================================================================== */
void imu_init(void)
{
    s_gyro_y_raw = 0;
    s_gyro_y_bias = 0;
    s_calib_cnt = 0;
    s_calib_sum = 0;
    s_imu_ok = 0;

    /* 逐飞库初始化（硬件 SPI3，失败保持无效：imu_gyro_y 返回 0） */
    if (imu660ra_init() == 0u) {
        s_imu_ok = 1u;
    }
}

int16 imu_gyro_y(void)
{
    int16 raw = 0;

    if (s_imu_ok == 0u) {
        return 0;
    }

    /* 读取最新三轴角速度（SPI 读，主循环 10ms 域调用，非 ISR） */
    imu660ra_get_gyro();
    raw = imu660ra_gyro_y;
    s_gyro_y_raw = raw;

    /* 零点标定阶段（停车态，未满 IMU_CALIB_N 次）：累积求均值 */
    if (s_calib_cnt < IMU_CALIB_N) {
        s_calib_sum += (int32)raw;
        s_calib_cnt++;
        if (s_calib_cnt >= IMU_CALIB_N) {
            /* 定点均值：先加半数四舍五入后除（无 float） */
            s_gyro_y_bias = (int16)((s_calib_sum + (int32)(IMU_CALIB_N / 2u))
                                    / (int32)IMU_CALIB_N);
        }
        return 0;       /* 标定期间输出 0（调用方尚未发车，安全） */
    }

    /* 去偏置输出（角速度零点修正） */
    return (int16)(raw - s_gyro_y_bias);
}
