/**
 * @file    app_types.h
 * @brief   全层共享公共类型与数据契约（仅类型/宏/extern 声明，禁止任何函数实现）
 * @layer   config（全层共享，L1~L4 均可 include，不构成反向依赖）
 *
 * 硬规范依据（AGENTS.md）：
 *   - 二-9  禁止控制热路径 float → 本文件所有物理量一律定点整数
 *   - 二-10 禁止 uint8 全幅图像数组 → 位图存储 IMG_STRIDE=24B/行
 *   - 二-12 禁止计时按帧计数 → elem_sm_t 内置 tick_cnt
 *   - 一-12 IAP Flash 安全锁 → Param_t 末尾 magic + crc16
 *
 * C89 / Keil C251 约束：
 *   - 无 float/double、无 C99 指定初始化、无 VLA
 *   - 大缓冲/大结构体经 XDATA 宏显式修饰（非 C251 测试环境自动退化）
 */

#ifndef APP_TYPES_H
#define APP_TYPES_H

#include "version.h"

/* =====================================================================
 * 一、Keil C251 存储修饰封装
 *   xdata：外部 RAM（帧位图、Param_t、历史路型队列等大对象）
 *   code ：ROM（const 默认参数表等只读对象）
 * 主机单元测试编译时（非 __C251__）退化为空，保证可移植验证。
 * ===================================================================== */
#ifdef __C251__
#define XDATA xdata
#define CODE  code
#else
#define XDATA
#define CODE
#endif

/* =====================================================================
 * 二、定点整型别名（Keil C251: char=8, int=16, long=32）
 *   Keil C251 目标编译直接复用逐飞库 zf_common_typedef.h，避免重复 typedef；
 *   主机侧（非 __C251__）使用本文件声明，保证静态验证可移植。
 * ===================================================================== */
#ifdef __C251__
#include "zf_common_typedef.h"
#else
typedef unsigned char  uint8;
typedef unsigned short uint16;
typedef unsigned int   uint32;
typedef signed char    int8;
typedef signed short   int16;
typedef signed int     int32;
#endif

/* =====================================================================
 * 三、图像几何宏（逐飞总钻风 MT9V03X 原生 188x120 灰度源图 → 2.88KB/帧位图）
 *   188 列不是 8 的整数倍：位图每行 24 字节，末字节仅高 4 位有效（低 4 位填 0）。
 * ===================================================================== */
#define IMG_W               188         /* 图像列数（逐飞 MT9V03X 原生宽度，AL422B 单字节=1 像素） */
#define IMG_H               120         /* 图像行数 */
#define IMG_STRIDE          ((IMG_W + 7) / 8) /* 位图每行字节数 = 24 */
#define IMG_BMP_FRAME_BYTES (IMG_H * IMG_STRIDE)  /* 2880B/帧 */

/* 行号语义常量（标定条件：摄像头型号已锁定为逐飞 总钻风 MT9V034，
 * 安装高度/镜头视场与处理窗口仍需实车标定后修订；
 * 当前取 GND22 标定参考值） */
#define ROW_NEAR            118         /* 最近视场行（车头前沿） */
#define ROW_FAR             27          /* 约 170cm 远处行（GND22 标定） */
#define COL_LEFT_EDGE       0
#define COL_RIGHT_EDGE      (IMG_W - 1)

/* 边线数组丢线哨兵：该行未找到边线 */
#define LINE_LOST           0xFFu

/* =====================================================================
 * 四、通用限幅/绝对值宏
 *   注意：x 会被多次求值，仅用于单变量/寄存器读取场合（AGENTS 二-9 定点纪律）。
 * ===================================================================== */
#define CLAMP(x, lo, hi) \
    (((x) < (lo)) ? (lo) : (((x) > (hi)) ? (hi) : (x)))

#define ABS_I32(x) \
    (((x) < 0) ? -(x) : (x))

/* =====================================================================
 * 五、车辆运行状态（stop_mgr 持有，安全锁/IAP 前置校验依据）
 *   除 CAR_RUNNING 外的所有状态：motor_drv 强制 PWM=0 + wheel_pi 积分清零。
 * ===================================================================== */
typedef enum {
    CAR_IDLE = 0,     /* 上电/未发车：电机安全锁生效 */
    CAR_CONFIG,       /* 调参/参数下发：电机安全锁生效 */
    CAR_RUNNING,      /* 发车运行中：控制闭环输出 */
    CAR_STOPPED,      /* 停车完成：电机安全锁生效 */
    CAR_FAULT         /* 堵转/急停/异常：电机安全锁生效 + 故障码上报 */
} CarState_e;

/* 停车/故障原因码（stop_mgr 持有，供保护层/日志查询） */
typedef enum {
    STOP_REASON_NONE = 0,
    STOP_REASON_KEY_STOP,
    STOP_REASON_KEY_FAULT,
    STOP_REASON_VISION_STALE,
    STOP_REASON_LINE_LOST,
    STOP_REASON_ENC_L_STALE,
    STOP_REASON_ENC_R_STALE,
    STOP_REASON_STALL,
    STOP_REASON_STARTLINE_DONE,
    STOP_REASON_OUTLET_WDOG,
    STOP_REASON_IMU_NOT_READY
} StopReason_e;

/* =====================================================================
 * 六、赛道元素类型（perception 识别输出）
 * ===================================================================== */
typedef enum {
    ELEM_NONE = 0,    /* 无（普通巡线） */
    ELEM_STRAIGHT,    /* 直道/超直道 */
    ELEM_CROSS,       /* 十字 */
    ELEM_RING,        /* 环岛 */
    ELEM_RAMP,        /* 坡道 */
    ELEM_OBS,         /* 障碍 */
    ELEM_STARTLINE    /* 起跑线 */
} ElemType_e;

/* =====================================================================
 * 七、元素状态机通用结构（AGENTS 接口约定）
 *   三要素：进入条件（frame_cnt 多帧确认）+ 距离/tick 兜底退出 + 误判回退。
 *   dist_anchor 单位 cm（编码器积分距离），禁止帧计数推进状态。
 * ===================================================================== */
typedef struct {
    uint8  step;        /* 当前状态步（元素自定义 0..N） */
    uint8  active;      /* 状态机激活标志（0=空闲） */
    int16  dist_anchor; /* 进入本步时的编码器距离锚点，cm */
    uint16 tick_cnt;    /* 本步已持续的 10ms tick 数（兜底超时基准） */
    uint32 frame_cnt;   /* 特征持续帧计数（多帧确认用，不参与超时判定） */
} elem_sm_t;

/* =====================================================================
 * 八、视觉输出契约 TrackInfo_t（perception 帧域生产 → control 10ms 只读消费）
 *   生产/消费均在主循环上下文协作执行（ISR 只置标志），无并发写冲突。
 *   img_stale：感知层检测到帧号停滞/重复帧时置位，控制层降级处理。
 * ===================================================================== */
typedef struct {
    uint32 frame_id;         /* 递增帧号（vision 层维护） */
    uint8  valid;            /* 本帧感知结果有效（0=整帧作废，控制沿用上帧） */
    uint8  img_stale;        /* 丢图保护：帧号超龄未更新（≥3 个 10ms tick 无新帧） */
    uint8  elem;             /* 当前主识别元素（ElemType_e） */
    uint8  elem_conf;        /* 元素置信度 0~100 */
    uint8  foresight_row;    /* 前瞻参考行（perception 建议值，control 可按元素覆盖） */
    uint8  top_row;          /* 中线最远可见行 */
    uint8  left_lost_cnt;    /* 左边线丢线行计数 */
    uint8  right_lost_cnt;   /* 右边线丢线行计数 */
    uint8  leftline[IMG_H];  /* 左边线列号，LINE_LOST=该行丢线 */
    uint8  rightline[IMG_H]; /* 右边线列号 */
    uint8  midline[IMG_H];   /* 中线列号（补线后） */
} TrackInfo_t;

/* =====================================================================
 * 九、全局参数结构 Param_t（flash 持久化 + 上位机在线调参，各层只读引用）
 *   生成代码中只允许出现 g_param.xxx，禁止裸魔数（AGENTS 二-5）。
 *   所有定点增益为 Q8（真实值 = 增益/256）。
 *   距离阈值单位 cm；时间阈值单位 10ms tick（AGENTS 二-12）。
 * ===================================================================== */
#define PARAM_MAGIC   0x5A33u    /* flash 参数区魔数 */
/* PARAM_VERSION 定义于 config/version.h（与固件版本/BUILD_ID 同源） */
#define FORE_TABLE_N  16         /* 速度→前瞻预查表项数 */
#define SPD_LVL_N     9          /* 速度档位表项数 */

/* 速度档位表索引（speed_planner 优先级链引用） */
#define SPD_IX_FINAL  0          /* 冲终点 */
#define SPD_IX_RING   1          /* 环岛 */
#define SPD_IX_RAMP   2          /* 坡道 */
#define SPD_IX_OBS    3          /* 障碍 */
#define SPD_IX_CROSS  4          /* 十字 */
#define SPD_IX_MAX    5          /* 超直道 */
#define SPD_IX_SHORT  6          /* 短直道 */
#define SPD_IX_CURVE1 7          /* 普通弯 */
#define SPD_IX_CURVE2 8          /* 深弯 */

typedef struct {
    /* --- 舵机（steer_ctrl） --- */
    uint16 servo_center_us;    /* 中位脉宽，us */
    uint16 servo_min_us;       /* 脉宽下限（机械限位保护） */
    uint16 servo_max_us;       /* 脉宽上限 */
    int16  steer_kp;           /* 基础 Kp，Q8（GND22: 4.1 → 1050） */
    int16  steer_kp_right;     /* 右打角独立 Kp（机械不对称补偿，GND22: 4.0 → 1024） */
    int16  steer_kd;           /* Kd，Q8 */
    int16  steer_err_max;      /* 误差限幅（GND22: 60） */
    int16  steer_err_dmax;     /* 误差帧间差限幅（GND22: 15） */
    int16  steer_err_ddmax;    /* 微分项限幅（GND22: 13） */
    uint16 servo_d_w0;         /* D 项 2 帧加权 0.8 → 16（/20，GND22 0.8/0.2） */
    uint16 servo_d_w1;         /* D 项 2 帧加权 0.2 → 4 */

    /* --- 动态前瞻（一-6：速度函数 + 误差二次偏移 + 元素覆盖三输入） --- */
    uint16 fore_min;           /* 低速前瞻行（GND22: 47） */
    uint16 fore_max;           /* 高速前瞻行（GND22: 63） */
    int16  fore_err_offset;    /* 误差二次偏移系数（err²/80² 加权） */
    uint16 fore_obs_row;       /* 障碍前瞻覆盖行（GND22: 58） */
    uint16 fore_ramp_row;      /* 坡道前瞻覆盖行（GND22: 61） */
    uint8  fore_table[FORE_TABLE_N];  /* 速度→前瞻 16 项预查表（定点查表替代抛物线） */

    /* --- 差速外环（diff_ctrl） --- */
    int16  diff_k;             /* 线性差速系数 Δv=(diff_k*err)>>8，Q8 */
    int16  diff_dv_max;        /* 差速量限幅（防单轮打滑，一-2 先限幅后增益） */

    /* --- 双轮 PI（wheel_pi，左右独立） --- */
    int16  wheel_kp;           /* 基础 Kp，Q8 */
    int16  wheel_ki;           /* 基础 Ki，Q8 */
    int16  wheel_kp_adj_r;     /* 右轮 Kp 增量（机械/电气差异补偿） */
    int16  wheel_ki_adj_r;     /* 右轮 Ki 增量 */
    int16  wheel_int_max;      /* 积分钳位上限（真抗饱和） */
    int16  wheel_int_min;      /* 积分钳位下限 */
    int16  wheel_out_max;      /* 输出限幅（PWM 满量程百分比） */
    uint16 wheel_dead_zone;    /* 速度误差死区 */
    uint16 stall_out_thr;      /* 堵转判定：输出阈值 */
    uint16 stall_spd_thr;      /* 堵转判定：速度阈值 */
    uint16 stall_tick_confirm; /* 堵转确认持续 tick（100=1s，一-11） */
    uint16 stall_enable_tick;  /* 发车后延时启用 tick（50=0.5s，一-11） */

    /* --- 元素判定阈值（一-3/一-4：多帧确认 + 距离兜底） --- */
    uint16 cross_confirm_frames;      /* 十字进入确认帧数（GND22: 4） */
    uint16 cross_exit_dist_cm;        /* 十字退出距离 */
    uint16 ring_d_in1_cm;             /* 环岛 step 距离兜底（GND22: 30/45/120） */
    uint16 ring_d_in2_cm;
    uint16 ring_d_in3_cm;
    uint16 ring_d_out1_cm;            /* 出环距离兜底（GND22: 5/15/60） */
    uint16 ring_d_out2_cm;
    uint16 ring_d_out3_cm;
    uint16 obs_dist_win_cm;           /* 障碍状态距离窗 */
    uint16 startline_min_dist_cm;     /* 起跑线识别启用距离（GND22: 发车 10m） */
    uint16 startline_stop_dist_cm;    /* 识别起跑线后滑行停车距离（GND22: 40） */
    uint16 elem_timeout_tick;         /* 元素状态机兜底超时，tick */

    /* --- 速度档位表（cm/s，speed_planner 优先级链引用） --- */
    uint16 spd_lvl[SPD_LVL_N];
    uint16 pre_decel_sub;      /* 长直道历史后对弯道/障碍额外预减速减量（一-9） */
    uint16 history_gate_cm;    /* 历史路型队列直道距离门控阈值，cm */

    /* --- L2 二值化（binarize） --- */
    uint16 bin_threshold;     /* 固定阈值（自适应关闭时生效） */
    uint8  bin_adapt_en;      /* 自适应阈值使能（大津/动态） */

    /* --- L3 搜线阈值（Phase 3） --- */
    uint8  line_ref_col;              /* 车体参考列（直行中线基准，像素） */
    uint8  line_seed_win;             /* 起点落暗区时左右搜索窗（像素） */
    uint8  line_min_width_px;         /* 最小有效白段宽度（像素） */
    uint8  line_width_tol_pct;        /* 行宽相对 half_width*2 容差（%） */
    uint8  line_fill_max_lost;        /* 单边丢线/远端外推最大连续行数 */
    uint8  line_lost_break;           /* 连续丢线停止上行搜索行数 */
    uint8  line_foresight_row;        /* 感知建议前瞻行 */
    uint8  stale_max_tick;            /* 丢图判定：无新帧 tick 阈值（3=30ms） */
    uint16 lost_stop_tick;            /* 持续失线/停帧强制停车 tick（100=1s） */

    /* --- L3 元素特征阈值（多帧确认 + 距离兜底，Phase 3） --- */
    uint16 cross_width_ratio_pct;     /* 十字行宽异常比（% of expected） */
    uint8  ring_lost_rows;            /* 环岛单侧丢线行数阈值 */
    uint8  ring_confirm_frames;       /* 环岛进入确认帧数 */
    uint16 ramp_width_ratio_pct;      /* 坡道宽度异常比（%） */
    int16  ramp_gyro_thr;             /* 坡道 IMU Y 轴角速度阈值 */
    uint8  ramp_confirm_frames;       /* 坡道确认帧数 */
    uint8  obs_jump_px;               /* 障碍边线跳变阈值（像素） */
    uint8  obs_confirm_frames;        /* 障碍确认帧数 */
    uint16 startline_width_ratio_pct; /* 起跑线宽度骤减比（%） */
    uint8  startline_jump_cnt;        /* 起跑线行内明暗跳变计数阈值 */
    uint8  startline_confirm_frames;  /* 起跑线确认帧数 */

    /* --- L4 控制阈值（Phase 3） --- */
    uint16 steer_rate_us_per_tick;    /* 舵机脉宽变化率限幅，us/10ms */
    uint8  fore_ring_row;             /* 环岛前瞻覆盖行 */
    uint16 straight_err_max;          /* 直道判定 |error| 上限（像素） */
    uint16 curve_err_min;             /* 弯道判定 |error| 下限（像素） */
    uint16 enc_pulse_per_cm;          /* 编码器脉冲→cm 换算（实车标定） */
    uint16 spd_accel_step;            /* 每 10ms tick 目标速度最大变化，cm/s */
    uint16 spd_min_cm_s;              /* 正常运行速度下限，cm/s */

    /* --- L4 安全保护/唯一出口（Phase 4 P0） --- */
    uint16 outlet_vmax_cm_s;          /* 出口绝对速度上限，cm/s */
    uint16 outlet_lease_tick;         /* 出口心跳租约阈值，tick */
    uint16 line_hold_tick;            /* 中线丢失输出 hold 阈值，tick */
    uint8  line_recover_frames;       /* 中线恢复需连续有效新帧数 */
    uint16 enc_stale_confirm_tick;    /* 单路编码器停更确认阈值，tick */

    /* --- 120 行赛道半宽标定表（像素，透视标定） ---
     * 标定条件：摄像头型号/高度/镜头未锁定，当前为占位线性近似，
     * Phase 2 实车标定后整体覆写（AGENTS 二-5 注明标定条件）。 */
    uint16 half_width[IMG_H];

    /* --- flash 校验（必须位于结构体末尾，整体 CRC 覆盖之前所有字段） --- */
    uint16 param_ver;   /* 参数布局版本（PARAM_VERSION） */
    uint16 param_size;  /* 结构体字节数（sizeof(Param_t)） */
    uint16 magic;
    uint16 crc16;
} Param_t;

/* C89 编译期容量断言：Param_t 必须能放入单页 512B 参数区 */
typedef char param_size_check[(sizeof(Param_t) <= 512) ? 1 : -1];

/* 运行参数唯一实例（定义于 param_default.c；flash_param 负责加载/保存） */
extern XDATA Param_t g_param;

/* 默认参数加载（param_default.c 实现；flash 校验失败时回退调用） */
void param_default_load(void);

#endif /* APP_TYPES_H */