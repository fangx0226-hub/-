/**
 * @file    param_default.c
 * @brief   全局参数默认值（g_param 唯一定义 + 默认值加载）
 * @layer   config
 *
 * 参数溯源：数值取自 GND22 国一源码审计（GND22_AUDIT.md 第 3 节），
 *   作为初值占位；所有阈值/增益须实车重标定后经 flash_param 持久化。
 *   标定条件未锁定项（半宽表/前瞻表）以线性近似占位并注明。
 *
 * C89 纪律：局部变量块顶声明；全部定点整数，无 float。
 */

#include "app_types.h"

/* =====================================================================
 * 运行参数唯一实例（XDATA；各层只读引用，写入仅限 param_default_load
 * 与 flash_param_load 两条路径，禁止散落直改）
 * ===================================================================== */
XDATA Param_t g_param;

/* =====================================================================
 * 默认参数加载（flash 校验失败回退路径）
 *   crc16 置 0：运行默认副本不参与 flash 校验；flash_param_save 时重算。
 * ===================================================================== */
void param_default_load(void)
{
    uint16 i = 0;

    /* --- 舵机（GND22 servo.c 溯源） --- */
    g_param.servo_center_us  = 1500u;   /* 数字舵机中位，需实车校准 */
    g_param.servo_min_us     = 1000u;   /* 机械限位保护占位 */
    g_param.servo_max_us     = 2000u;
    g_param.steer_kp         = 1050;    /* Q8：4.10（GND22 S_kp=4.1） */
    g_param.steer_kp_right   = 1024;    /* Q8：4.00（GND22 S_kp_r=4.0，右不对称补偿） */
    g_param.steer_kd         = 384;     /* Q8：1.50（GND22 注释 D≈P/3 经验） */
    g_param.steer_err_max    = 60;      /* GND22 实证 ±60 */
    g_param.steer_err_dmax   = 15;      /* 帧间差 ±15 */
    g_param.steer_err_ddmax  = 13;      /* 微分 ±13 */
    g_param.servo_d_w0       = 16;      /* D 项 2 帧加权 0.8 → 16/20 */
    g_param.servo_d_w1       = 4;       /* 0.2 → 4/20 */

    /* --- 动态前瞻（GND22 47~63 二次抛物线 → 16 项查表占位） --- */
    g_param.fore_min         = 47u;
    g_param.fore_max         = 63u;
    g_param.fore_err_offset  = 4;       /* 误差二次偏移系数占位 */
    g_param.fore_obs_row     = 58u;     /* GND22 障碍前瞻覆盖 */
    g_param.fore_ramp_row    = 61u;     /* GND22 坡道前瞻覆盖 */
    /* 前瞻表：低速→fore_max（看得近），高速→fore_min 线性近似
     * 标定条件：摄像头型号已锁定逐飞 总钻风 MT9V034，安装高度/视场未锁定，
     * 实车替换为实测标定表 */
    for (i = 0; i < FORE_TABLE_N; i++) {
        g_param.fore_table[i] = (uint8)(g_param.fore_max
            - (uint16)(i * (uint16)(g_param.fore_max - g_param.fore_min))
              / (uint16)(FORE_TABLE_N - 1));
    }

    /* --- 差速外环（新平台新增，双电机差速） --- */
    g_param.diff_k           = 128;     /* Q8：0.5 初值，实车标定 */
    g_param.diff_dv_max      = 60;      /* 差速限幅（先限幅后增益，一-2） */

    /* --- 双轮 PI（GND22 motor.c 变速 PID 经验折算） --- */
    g_param.wheel_kp         = 640;     /* Q8：2.5 占位 */
    g_param.wheel_ki         = 128;     /* Q8：0.5 占位 */
    g_param.wheel_kp_adj_r   = 0;
    g_param.wheel_ki_adj_r   = 0;
    g_param.wheel_int_max    = 5000;    /* GND22 积分钳位上限 */
    g_param.wheel_int_min    = -3000;   /* GND22 不对称钳位 */
    g_param.wheel_out_max    = 7500;    /* PWM 输出限幅（DRV8701E 满量程校准） */
    g_param.wheel_dead_zone  = 5;       /* GND22 死区 ±5 */
    g_param.stall_out_thr    = 4000;    /* GND22 堵转输出阈值 */
    g_param.stall_spd_thr    = 10;      /* GND22 堵转速度阈值 */
    g_param.stall_tick_confirm = 100u;  /* 100 tick = 1s（一-11） */
    g_param.stall_enable_tick  = 50u;   /* 50 tick = 0.5s 发车后启用（一-11） */

    /* --- 元素判定阈值（GND22 距离参数，cm 单位） --- */
    g_param.cross_confirm_frames    = 4u;     /* 十字 4 帧确认（一-3） */
    g_param.cross_exit_dist_cm      = 10u;    /* GND22 出十字 5/10cm */
    g_param.ring_d_in1_cm           = 30u;    /* GND22 进环 0.3m */
    g_param.ring_d_in2_cm           = 45u;    /* 0.45m */
    g_param.ring_d_in3_cm           = 120u;   /* 1.2m */
    g_param.ring_d_out1_cm          = 5u;     /* GND22 出环 0.05m */
    g_param.ring_d_out2_cm          = 15u;    /* 0.15m */
    g_param.ring_d_out3_cm          = 60u;    /* 0.6m */
    g_param.obs_dist_win_cm         = 15u;    /* GND22 障碍窗 */
    g_param.startline_min_dist_cm   = 1000u;  /* 发车 10m 后启用 */
    g_param.startline_stop_dist_cm  = 40u;    /* GND22 停车滑行 0.4m */
    g_param.elem_timeout_tick       = 600u;   /* 元素兜底超时 6s 占位 */

    /* --- 速度档位（cm/s，GND22 优先级链溯源，实车重标） --- */
    g_param.spd_lvl[SPD_IX_FINAL]  = 600u;   /* GND22 冲线 */
    g_param.spd_lvl[SPD_IX_RING]   = 310u;   /* GND22 s_huan 低位档 */
    g_param.spd_lvl[SPD_IX_RAMP]   = 230u;   /* GND22 s_podao */
    g_param.spd_lvl[SPD_IX_OBS]    = 230u;   /* GND22 s_obs */
    g_param.spd_lvl[SPD_IX_CROSS]  = 350u;   /* GND22 s_cross */
    g_param.spd_lvl[SPD_IX_MAX]    = 450u;   /* GND22 s_max */
    g_param.spd_lvl[SPD_IX_SHORT]  = 360u;   /* GND22 s_zhi */
    g_param.spd_lvl[SPD_IX_CURVE1] = 330u;   /* GND22 s_wan1 */
    g_param.spd_lvl[SPD_IX_CURVE2] = 300u;   /* GND22 s_wan2 */
    g_param.pre_decel_sub          = 60u;    /* GND22 直道后预减速 50-70 取中 */
    g_param.history_gate_cm        = 150u;   /* 历史队列直道距离门控占位 */

    /* --- L2 二值化 --- */
    g_param.bin_threshold   = 128u;    /* MT9V034 灰度中值占位，实车标定 */
    g_param.bin_adapt_en    = 1u;      /* 默认启用自适应（大津/动态） */

    /* --- L3 搜线阈值（Phase 3） --- */
    g_param.line_ref_col     = 94u;    /* 车体参考列 = IMG_W/2（原生 188 宽），实车按安装偏置标定 */
    g_param.line_seed_win    = 12u;    /* 起点落暗区搜索窗占位 */
    g_param.line_min_width_px = 6u;    /* 最小白段宽度占位 */
    g_param.line_width_tol_pct = 60u;  /* 行宽容差 ±60%（标定条件：半宽表占位） */
    g_param.line_fill_max_lost = 10u;  /* 单边/远端补线最大连续行占位 */
    g_param.line_lost_break  = 6u;     /* 连续丢 6 行停止上行（GND22 思想） */
    g_param.line_foresight_row = 50u;  /* 感知建议前瞻行占位 */
    g_param.stale_max_tick   = 3u;     /* 3 tick = 30ms 无新帧判丢图 */
    g_param.lost_stop_tick   = 100u;   /* 100 tick = 1s 持续失线/停帧停车 */

    /* --- L3 元素特征阈值（Phase 3，实车重标） --- */
    g_param.cross_width_ratio_pct = 140u;   /* 行宽 ≥1.4 倍预期判宽行 */
    g_param.ring_lost_rows   = 8u;     /* 单侧连续丢线 ≥8 行判环岛候选 */
    g_param.ring_confirm_frames = 3u;  /* 环岛 3 帧确认占位 */
    g_param.ramp_width_ratio_pct = 130u; /* 坡道宽行比值占位 */
    g_param.ramp_gyro_thr    = 200;    /* IMU Y 角速度阈值占位（实车标定） */
    g_param.ramp_confirm_frames = 3u;  /* 坡道 3 帧 IMU 确认占位 */
    g_param.obs_jump_px      = 10u;    /* 边线跳变 10px（GND22 实证） */
    g_param.obs_confirm_frames = 3u;   /* 障碍 3 帧确认占位 */
    g_param.startline_width_ratio_pct = 60u; /* 行宽 ≤0.6 倍预期判骤减 */
    g_param.startline_jump_cnt = 4u;   /* 行内明暗跳变计数阈值（GND22 黑边计 2 次） */
    g_param.startline_confirm_frames = 2u;   /* 起跑线确认帧数占位 */

    /* --- L4 控制阈值（Phase 3） --- */
    g_param.steer_rate_us_per_tick = 100u;  /* 舵机变化率限幅 100us/10ms 占位 */
    g_param.fore_ring_row    = 56u;    /* 环岛前瞻覆盖行占位 */
    g_param.straight_err_max = 8u;     /* 直道判定 |err| ≤8px 占位 */
    g_param.curve_err_min    = 20u;    /* 弯道判定 |err| ≥20px 占位 */
    g_param.enc_pulse_per_cm = 100u;   /* 编码器脉冲/厘米占位，实车标定 */
    g_param.spd_accel_step   = 30u;    /* 每 tick 最大速度变化 30cm/s 占位 */
    g_param.spd_min_cm_s     = 120u;   /* 运行速度下限 120cm/s 占位 */

    /* --- L4 安全保护/唯一出口（Phase 4 P0） --- */
    g_param.outlet_vmax_cm_s       = 600u;  /* 出口绝对速度上限，实车标定 */
    g_param.outlet_lease_tick      = 10u;   /* 100ms 无出口心跳 → 看门狗归零 */
    g_param.line_hold_tick         = 5u;    /* 50ms 无有效中线 → hold 零输出 */
    g_param.line_recover_frames    = 3u;    /* 连续 3 个有效新帧才解除 hold */
    g_param.enc_stale_confirm_tick = 20u;   /* 200ms 单路编码器停更确认 */

    /* --- 120 行赛道半宽表（透视标定，一-9 审计建议重标） ---
     * 占位线性近似（按原生 188 宽等比占位）：远端(行0)≈29px → 近端(行118)≈82px。
     * 标定条件：摄像头型号已锁定逐飞 总钻风 MT9V034（188x120），
     * 安装高度/视场未锁定，实车按"few 关键行实测 + 插值生成"整体覆写
     * （GND22_AUDIT 2.4 节）。 */
    for (i = 0; i < IMG_H; i++) {
        g_param.half_width[i] = 29u + (uint16)(i * 53u) / 118u;
    }

    /* --- flash 校验字段 --- */
    g_param.param_ver = PARAM_VERSION;
    g_param.param_size = (uint16)sizeof(Param_t);
    g_param.magic = PARAM_MAGIC;
    g_param.crc16 = 0u;      /* 保存时由 flash_param 重算 */
}