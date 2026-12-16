/**
 * @file    vision.c
 * @brief   L2 二值化层实现（FIFO 行读出 + 大津阈值 + 位打包 + ping-pong）
 * @layer   L2 vision
 *
 * 核心流程（每帧，主循环上下文）：
 *   camera_fifo_rewind → 逐行 camera_fifo_read_row(188B 行缓冲)
 *   → 用【上一帧统计的 Otsu 阈值】同步二值化 → 位打包写后台位图
 *   → 逐像素累积本帧直方图 hist[256] → 帧末大津整数计算更新下一帧阈值
 *   → 交换 ping-pong 索引 + 置就绪。
 *   原始灰度仅存在于 188B 行缓冲的流通过程，全幅不驻留 MCU RAM
 *   （AGENTS 接口约定）。
 *
 * 极性约定（perception 搜线依赖）：位图 1=白（赛道），0=黑（背景/边线外）。
 * 位图几何：188x120 原生分辨率，每行 IMG_STRIDE=24 字节，末字节仅高 4 位有效
 *   （188 = 23*8 + 4，低 4 位补 0）。
 *
 * 大津整数定点（AGENTS 二-9：无 float）：
 *   判据 D = (w0*w1/total) * (u0-u1)^2，各量 uint32：
 *     w0*w1 ≤ (total/2)^2 = 1.27e8（32 位安全）
 *     除 total 后 ≤ 5640，乘 (u0-u1)^2 ≤ 65025 → D ≤ 3.67e8（32 位安全）
 *   逐级遍历 256 灰度级，取 D 最大者为阈值。
 *   已知特性（主机验证 tests/phase2_host_check.py 证实）：判据在
 *   "空谷/平顶"区间恒定时，整数截断噪声会使 argmax 在谷内漂移，
 *   但两阈值间均为谷区噪声像素，分割结构等价（占比 <1%）；真实
 *   赛道双峰分离度远高于测试分布，实际影响可忽略。
 *
 * 双分支：CAM_MT9V034（灰度+Otsu） / CAM_OV7725（硬件二值化直打包）。
 */

#include "vision.h"
#include "hal_drivers.h"

/* =====================================================================
 * 全局位图双缓冲（定义于此；perception 经 vision_get_frame 只读消费）
 * ===================================================================== */
XDATA uint8 g_img_bitmap[2][IMG_H][IMG_STRIDE];
uint8  g_img_active_idx = 0;      /* 最新完成帧缓冲索引 */
uint32 g_img_frame_id = 0;        /* 递增帧号（camera 锁存计数同步） */

/* =====================================================================
 * 内部状态
 * ===================================================================== */
static XDATA uint8  s_row_buf[IMG_W];       /* 188B 行缓冲（灰度单行流通） */
static XDATA uint16 s_hist[256];            /* 本帧灰度直方图（512B） */
static uint16 s_otsu_th;                    /* 生效阈值=上一帧 Otsu 结果 */
static uint8  s_frame_ready = 0;            /* 存在未消费新帧 */

/* Otsu 判据中间量总安全上限（见文件头推导）：
 *   D = t * d * d，t=(w0*w1)/total ≤ 4800，d=|u0-u1| ≤ 255 */

/* =====================================================================
 * 大津阈值整数计算（由 s_hist 更新 s_otsu_th）
 *   返回计算所得阈值（uint16，0~255）
 * ===================================================================== */
static uint16 otsu_compute(void)
{
    uint32 total = 0u;        /* 总像素数 = IMG_H*IMG_W = 22560 */
    uint32 sum_all = 0u;      /* 灰度总和 */
    uint32 w0 = 0u;           /* 类 0 权重（像素计数累积） */
    uint32 sum0 = 0u;         /* 类 0 灰度和累积 */
    uint32 w1 = 0u;
    uint32 sum1 = 0u;
    int32  u0 = 0;
    int32  u1 = 0;
    int32  d = 0;
    uint32 t = 0u;
    uint32 d_best = 0u;
    uint16 th = 0u;
    uint16 i = 0u;

    /* 总量统计（灰度级遍历，非像素遍历：256 次循环，非 ISR 热路径） */
    for (i = 0; i < 256u; i++) {
        total += (uint32)s_hist[i];
        sum_all += (uint32)s_hist[i] * (uint32)i;
    }
    if (total == 0u) {
        return s_otsu_th;     /* 空直方图（异常保护）：沿用旧阈值 */
    }

    /* 逐级分割搜索最大类间方差（整数判据，见文件头溢出分析） */
    for (i = 0; i < 256u; i++) {
        w0 += (uint32)s_hist[i];
        sum0 += (uint32)s_hist[i] * (uint32)i;
        if (w0 == 0u) {
            continue;         /* 空类跳过 */
        }
        w1 = total - w0;
        if (w1 == 0u) {
            break;            /* 全部归入类 0，后续无意义 */
        }
        /* 类均值（整数除法，先加半数四舍五入） */
        u0 = (int32)((sum0 + (w0 >> 1)) / w0);
        sum1 = sum_all - sum0;
        u1 = (int32)((sum1 + (w1 >> 1)) / w1);
        /* 判据 D = (w0*w1/total) * (u0-u1)^2 */
        d = u0 - u1;
        if (d < 0) {
            d = -d;
        }
        t = ((w0 * w1) / total);
        {
            uint32 dd = (uint32)d * (uint32)d;
            uint32 dv = t * dd;    /* ≤ 4800*65025 ≈ 3.1e8，32 位安全 */
            if (dv > d_best) {
                d_best = dv;
                th = i;
            }
        }
    }
    return th;
}

/* =====================================================================
 * 行处理：MT9V034 灰度分支
 *   用【上一帧阈值】二值化写位图 + 累积本帧直方图
 *   bit=1 表示白（灰度 > 阈值），MSB 在前（列 0 = 字节最高位）
 * ===================================================================== */
static void row_pack_gray(uint8 row, uint16 threshold)
{
    uint16 col = 0;
    uint8  byte_idx = 0;
    uint8  bit_mask = 0x80u;   /* 从最高位开始（列 0 → bit7） */
    uint8  acc = 0;
    uint8  g = 0;

    byte_idx = 0;
    for (col = 0; col < IMG_W; col++) {
        g = s_row_buf[col];
        /* 本帧直方图累积（下一帧 Otsu 输入） */
        s_hist[g]++;
        /* 用上一帧阈值同步二值化（本帧生效阈值） */
        if ((uint16)g > threshold) {
            acc |= bit_mask;   /* 白 → 1 */
        }
        bit_mask = (uint8)(bit_mask >> 1);
        if (bit_mask == 0u) {
            g_img_bitmap[1u - g_img_active_idx][row][byte_idx] = acc;
            acc = 0;
            bit_mask = 0x80u;
            byte_idx++;
        }
    }
    /* 188 列末字节不足 8 位：写入剩余高位（低 4 位保持 0） */
    if (byte_idx < (uint8)IMG_STRIDE) {
        g_img_bitmap[1u - g_img_active_idx][row][byte_idx] = acc;
    }
}

/* =====================================================================
 * 行处理：OV7725 硬件二值化分支
 *   读出即 0/253 二值，直接按 >128 打包（无直方图/无 Otsu）
 * ===================================================================== */
static void row_pack_binary(uint8 row)
{
    uint16 col = 0;
    uint8  byte_idx = 0;
    uint8  bit_mask = 0x80u;
    uint8  acc = 0;

    byte_idx = 0;
    for (col = 0; col < IMG_W; col++) {
        if (s_row_buf[col] > 128u) {
            acc |= bit_mask;   /* 白 → 1 */
        }
        bit_mask = (uint8)(bit_mask >> 1);
        if (bit_mask == 0u) {
            g_img_bitmap[1u - g_img_active_idx][row][byte_idx] = acc;
            acc = 0;
            bit_mask = 0x80u;
            byte_idx++;
        }
    }
    /* 188 列末字节不足 8 位：写入剩余高位（低 4 位保持 0） */
    if (byte_idx < (uint8)IMG_STRIDE) {
        g_img_bitmap[1u - g_img_active_idx][row][byte_idx] = acc;
    }
}

/* =====================================================================
 * 接口实现
 * ===================================================================== */
void vision_init(void)
{
    uint16 i = 0;

    for (i = 0; i < 256u; i++) {
        s_hist[i] = 0;
    }
    /* 首帧阈值取 param 固定阈值（Otsu 无历史时的冷启动值） */
    s_otsu_th = g_param.bin_threshold;
    s_frame_ready = 0;
    g_img_active_idx = 0;
    g_img_frame_id = 0;
}

void vision_reset(void)
{
    s_frame_ready = 0;
    g_img_frame_id = 0;
    /* 阈值历史同步复位（调度层发车前统一调用） */
    s_otsu_th = g_param.bin_threshold;
}

uint8 vision_frame_process(void)
{
    uint8  row = 0;
    uint8  write_idx = 0;
    uint16 i = 0;

    /* 前置：场中断已锁存整帧 */
    if (camera_frame_locked() == 0u) {
        return 0;
    }

    /* 清零本帧直方图（MT9V034 分支统计用；OV7725 分支空转开销可忽略） */
#if (CAM_TYPE == CAM_MT9V034)
    if (g_param.bin_adapt_en != 0u) {
        for (i = 0; i < 256u; i++) {
            s_hist[i] = 0;
        }
    }
#endif

    /* FIFO 读指针复位至帧首（RRST+OE 时序） */
    camera_fifo_rewind();

    /* 逐行读出+同步二值化写入后台缓冲（1 - active 为写侧） */
    write_idx = (uint8)(1u - g_img_active_idx);
    for (row = 0; row < IMG_H; row++) {
        camera_fifo_read_row(s_row_buf, IMG_W);
#if (CAM_TYPE == CAM_MT9V034)
        if (g_param.bin_adapt_en != 0u) {
            row_pack_gray(row, s_otsu_th);
        } else {
            /* 自适应关闭：固定阈值（bin_adapt_en==0） */
            row_pack_gray(row, g_param.bin_threshold);
        }
#else
        row_pack_binary(row);
#endif
    }
    (void)write_idx;

    /* 帧末：大津更新下一帧阈值（上一帧统计→本帧末计算→下一帧生效） */
#if (CAM_TYPE == CAM_MT9V034)
    if (g_param.bin_adapt_en != 0u) {
        s_otsu_th = otsu_compute();
    }
#endif

    /* ping-pong 交换 + 帧号同步 + 置就绪（消费方 perception 帧 ID 一致性） */
    g_img_active_idx = (uint8)(1u - g_img_active_idx);
    g_img_frame_id = camera_frame_id();
    s_frame_ready = 1;
    return 1;
}

uint8 vision_frame_ready(void)
{
    return s_frame_ready;
}

uint8 vision_get_frame(const uint8 **bitmap, uint32 *frame_id)
{
    if ((s_frame_ready == 0u) || (bitmap == 0) || (frame_id == 0)) {
        return 0;
    }
    /* 消费最新完成帧（active 侧只读）；就绪标志消费后清零 */
    *bitmap = &g_img_bitmap[g_img_active_idx][0][0];
    *frame_id = g_img_frame_id;
    s_frame_ready = 0;
    return 1;
}