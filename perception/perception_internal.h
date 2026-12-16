/**
 * @file    perception_internal.h
 * @brief   L3 感知层内部共享上下文（仅 perception/*.c 使用，禁止上层包含）
 * @layer   L3 perception
 *
 * 说明：元素状态机五接口（ELEMENT_SM_API）无参数签名由 perception.h 契约固定，
 *   因此帧特征、里程/时基与 TrackInfo 指针经本内部上下文传递；
 *   这是 L3 私有共享状态，不构成跨层穿透（AGENTS 二-14）。
 */

#ifndef PERCEPTION_INTERNAL_H
#define PERCEPTION_INTERNAL_H

#include "app_types.h"
#include "perception.h"

/* 每帧由 findline 填充的几何特征（元素判定只读取这些量化特征） */
typedef struct {
    uint16 max_width_ratio_pct;   /* 扫描行最大 白段宽/预期宽 百分比 */
    uint16 near_width_ratio_pct;  /* 近端行宽比（0=无有效测量） */
    uint8  near_valid_rows;       /* 近端窗口内有效中线行数 */
    uint8  mid_valid_rows;        /* 全扫描有效中线行数 */
    uint8  wide_row_cnt;          /* 白段宽 ≥ cross_width_ratio_pct 的行数 */
    uint8  narrow_row_cnt;        /* 白段宽 ≤ startline_width_ratio_pct 的行数 */
    uint8  edge_jump_px;          /* 相邻有效行边线最大跳变（像素） */
    uint8  start_jump_cnt;        /* 近端行内明暗跳变次数（起跑线特征） */
    uint8  lost_left_near;        /* 左边线丢线行数 */
    uint8  lost_right_near;       /* 右边线丢线行数 */
    uint8  strong_side;           /* 强丢线侧：1=左丢, 2=右丢, 0=无 */
    uint8  raw_wide_seen;         /* 本帧存在宽行候选（十字/坡道/环岛） */
} PerceptionFeatures_t;

typedef struct {
    TrackInfo_t        *track;        /* 当前帧输出对象 */
    int32               odom_cm;      /* 编码器累计里程基准 */
    uint32              tick;         /* 系统 10ms tick 时基 */
    int16               imu_gyro_y;   /* 10ms 域输入 IMU Y 角速度（坡道确认） */
    PerceptionFeatures_t feat;        /* 本帧几何特征 */
    uint32              last_frame_id;/* 上一帧帧号（重复帧/停滞检测） */
    uint32              last_tick;    /* 上一帧到达 tick */
    uint8               has_last_frame;
} PerceptionCtx_t;

/* 全局唯一上下文（定义于 perception.c；仅 L3 内部访问） */
extern PerceptionCtx_t g_pctx;

/* =====================================================================
 * 内部函数契约
 * ===================================================================== */
/* 位图 → 基础搜线 + 特征量化 + 多帧加权斜率补线（findline.c） */
void findline_process(const uint8 *bitmap);
void findline_reset(void);

/* tick 增量计算（元素状态机兜底计时用）：更新 *last_tick，返回差值（钳位） */
uint16 perception_tick_delta(uint32 *last_tick);

/* 元素状态机 tick 累加（饱和到 uint16，防回绕） */
void elem_sm_tick(elem_sm_t *sm, uint32 *last_tick);

/* 元素状态机只读查询（由 perception.c 汇总优先级与 TrackInfo.elem） */
uint8 element_cross_active(void);
uint8 element_cross_step(void);

uint8 element_ring_active(void);
uint8 element_ring_step(void);
int16 element_ring_order(void);       /* 环岛进入计数（误判回退 hd_order--） */
uint8 element_ring_side(void);        /* 1=左环 2=右环 0=无 */

uint8 element_ramp_active(void);
uint8 element_obs_active(void);
uint8 element_startline_active(void);

#endif /* PERCEPTION_INTERNAL_H */
