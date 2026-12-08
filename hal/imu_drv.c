/**
 * @file    imu_drv.c
 * @brief   L1 姿态/角速度驱动实现（坡道判定输入）
 * @layer   L1 hal
 *
 * 职责：为 L4/L3 提供 Y 轴角速度原始值（GND22 坡道判定的惯性确认输入，
 *   AGENTS 一-6）。零漂标定：上电停车态采集 N 次求均值作为零点偏置
 *   （GND22 AUDIT 模块四-8：MPU6050 零漂处理重做）。
 *
 * 逐飞库对接：主板姿态传感器口 IIC/SPI（逐飞库 IMU API）；
 *   TODO(LOCK): 传感器型号（MPU6050 兼容/ICM 系列）与总线制式实车锁定。
 */

#include "hal_drivers.h"

/* 零点标定采样数（上电停车态采集 64 次求均值 → 零点偏置） */
#define IMU_CALIB_N         64u

/* =====================================================================
 * 内部状态
 * ===================================================================== */
static int16  s_gyro_y_raw = 0;     /* 最近一次采样的 Y 轴角速度原始值 */
static int16  s_gyro_y_bias = 0;    /* 零点偏置（标定均值） */
static uint16 s_calib_cnt = 0;      /* 标定进度计数 */
static int32  s_calib_sum = 0;      /* 标定累加和 */

/* =====================================================================
 * 内部：读取传感器单次原始值
 *   TODO(LOCK): 逐飞库 IMU 读取 API 实车接入（IIC/SPI 读陀螺仪 Y 轴
 *   寄存器）；当前返回最近缓存值，语义占位不造假数据。
 * ===================================================================== */
static int16 imu_read_raw(void)
{
    return s_gyro_y_raw;    /* 占位：逐飞库 API 接入后改为实时读取 */
}

/* =====================================================================
 * 接口实现
 * ===================================================================== */
void imu_init(void)
{
    s_gyro_y_raw = 0;
    s_gyro_y_bias = 0;
    s_calib_cnt = 0;
    s_calib_sum = 0;

    /* 传感器总线初始化（逐飞库 IMU init：IIC/SPI 通道
     * TODO(LOCK) 实车锁定）；零点标定在停车态由首次调用累积完成 */
}

int16 imu_gyro_y(void)
{
    int16 raw = 0;

    raw = imu_read_raw();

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