/**
 * @file    findline.c
 * @brief   L3 基础搜线（位图输入）+ 几何特征量化 + 多帧加权斜率外推补线
 * @layer   L3 perception
 *
 * 算法来源与继承（AGENTS.md）：
 *   - 位图位测试（二-10：禁止 uint8 全幅图像数组）
 *   - 逐行 seed 向两侧扩展白段，单边丢线按 half_width 表补线（培训 4.3/4.5）
 *   - 行宽/位置可信检查，双边丢失报无效，禁止用 0 偏差冒充居中
 *   - 远端补线用多帧加权斜率 0.6/0.2/0.2 → (x*12+y*4+z*4)/20（一-8）
 *   - 所有阈值来自 g_param，无裸魔数（二-5）
 *   - C89 / 无 float / 无 // 注释 / 无空语句（二-1/二-9）
 *
 * 位图极性（vision.c 约定）：1=白（赛道），0=黑（背景/边线外）。
 * 行号方向：0=图像顶部（远），ROW_NEAR=近端，扫描从近到远（row 递减）。
 */

#include "perception_internal.h"

/* 斜率多帧加权：0.6/0.2/0.2 定点整数（AGENTS 一-8） */
#define SLOPE_DEN       20
#define SLOPE_W_NOW     12
#define SLOPE_W_HIS1    4
#define SLOPE_W_HIS2    4

/* 上一帧中线（跨帧连续性 seed；120B 静态缓冲） */
static XDATA uint8 s_prev_mid[IMG_H];
/* 近三帧斜率历史（加权用） */
static int16 s_slope_h0 = 0;
static int16 s_slope_h1 = 0;

/* 位图单像素读取：行 row、列 col → 0/1 */
static uint8 bmp_bit(const uint8 *bitmap, uint8 row, uint8 col)
{
    uint16 idx = (uint16)((uint16)row * (uint16)IMG_STRIDE + (uint16)(col >> 3));
    return (uint8)((bitmap[idx] >> (7u - (col & 7u))) & 1u);
}

/* 钳位到合法列 [0, IMG_W-1]（整数实现，无 float） */
static uint8 clamp_col(int16 col)
{
    if (col < 0) {
        return (uint8)COL_LEFT_EDGE;
    }
    if (col > COL_RIGHT_EDGE) {
        return (uint8)COL_RIGHT_EDGE;
    }
    return (uint8)col;
}

/* 绝对值 int16 */
static uint8 abs_diff_u8(uint8 a, uint8 b)
{
    if (a >= b) {
        return (uint8)(a - b);
    }
    return (uint8)(b - a);
}

void findline_process(const uint8 *bitmap)
{
    TrackInfo_t *tr = g_pctx.track;
    PerceptionFeatures_t *ft = &g_pctx.feat;
    uint8 row = 0;
    uint8 seed = 0;
    uint8 col = 0;
    uint8 L = 0;
    uint8 R = 0;
    uint8 found = 0;
    uint8 hasL = 0;
    uint8 hasR = 0;
    uint8 width_ok = 0;
    uint8 prev_mid_valid = 0;
    uint8 prev_mid = 0;
    uint8 prev_real_valid = 0;
    uint8 prev_L = 0;
    uint8 prev_R = 0;
    uint8 lost_streak = 0;
    uint8 top_row = ROW_NEAR;
    uint8 has_top = 0;
    uint8 last_filled_row = ROW_NEAR;
    uint8 fill_cnt = 0;
    uint16 exp_w = 0;
    uint16 raw_w = 0;
    uint16 ratio = 0;
    uint16 max_ratio = 0;
    uint16 near_ratio = 0;
    uint8 jump = 0;
    uint8 max_jump = 0;
    uint8 trans_cnt = 0;
    uint8 prev_bit = 0;
    uint8 cur_bit = 0;
    uint8 near_row_ix = 0;
    uint8 col_loop = 0;
    int16 seed_try = 0;
    int16 row_i = 0;
    int16 mid_calc = 0;
    int16 ext_mid = 0;
    uint8 r2 = 0;
    uint8 found_r2 = 0;
    int16 slope_now = 0;
    int16 slope_final = 0;
    int16 delta_px = 0;
    int16 denom_px = 1;
    uint8 fill_limit = 0;

    /* ---------- 初始化本帧输出与特征 ---------- */
    for (row = 0; row < IMG_H; row++) {
        tr->leftline[row] = LINE_LOST;
        tr->rightline[row] = LINE_LOST;
        tr->midline[row] = LINE_LOST;
    }
    tr->left_lost_cnt = 0;
    tr->right_lost_cnt = 0;
    tr->top_row = ROW_NEAR;
    tr->valid = 0;
    ft->max_width_ratio_pct = 0;
    ft->near_width_ratio_pct = 0;
    ft->near_valid_rows = 0;
    ft->mid_valid_rows = 0;
    ft->wide_row_cnt = 0;
    ft->narrow_row_cnt = 0;
    ft->edge_jump_px = 0;
    ft->start_jump_cnt = 0;
    ft->lost_left_near = 0;
    ft->lost_right_near = 0;
    ft->strong_side = 0;
    ft->raw_wide_seen = 0;
    near_row_ix = ROW_NEAR;
    fill_limit = g_param.line_fill_max_lost;

    /* ---------- 近端行内明暗跳变计数（起跑线特征，培训 4.x） ---------- */
    prev_bit = bmp_bit(bitmap, near_row_ix, 0);
    for (col_loop = 1; col_loop < IMG_W; col_loop++) {
        cur_bit = bmp_bit(bitmap, near_row_ix, col_loop);
        if (cur_bit != prev_bit) {
            trans_cnt++;
        }
        prev_bit = cur_bit;
    }
    ft->start_jump_cnt = trans_cnt;

    /* ---------- 从近到远逐行扫描（ROW_NEAR → ROW_FAR） ---------- */
    for (row_i = (int16)ROW_NEAR; row_i >= (int16)ROW_FAR; row_i--) {
        row = (uint8)row_i;

        /* 1. 选择 seed：上文有效中点 → 上一帧对应行 → 参考列 */
        if (prev_mid_valid != 0) {
            seed = prev_mid;
        } else if (s_prev_mid[row] != LINE_LOST) {
            seed = s_prev_mid[row];
        } else {
            seed = g_param.line_ref_col;
        }
        if (seed >= IMG_W) {
            seed = g_param.line_ref_col;
        }

        /* 2. seed 落在暗区时在搜索窗内找最近的白像素（禁止盲搜） */
        found = 0;
        if (bmp_bit(bitmap, row, seed) != 0u) {
            found = 1;
        } else {
            for (seed_try = 1; seed_try <= (int16)g_param.line_seed_win; seed_try++) {
                if (((int16)seed - seed_try) >= 0) {
                    if (bmp_bit(bitmap, row, (uint8)(seed - seed_try)) != 0u) {
                        seed = (uint8)(seed - seed_try);
                        found = 1;
                        break;
                    }
                }
                if (((int16)seed + seed_try) < (int16)IMG_W) {
                    if (bmp_bit(bitmap, row, (uint8)(seed + seed_try)) != 0u) {
                        seed = (uint8)(seed + seed_try);
                        found = 1;
                        break;
                    }
                }
            }
        }

        if (found == 0u) {
            /* 整行无可信白段（全黑/遮挡）：如实记丢线，不延续假中线 */
            tr->left_lost_cnt++;
            tr->right_lost_cnt++;
            lost_streak++;
            if (lost_streak >= g_param.line_lost_break) {
                break;
            }
            continue;
        }

        /* 3. 从 seed 向两侧扩展白段 */
        L = seed;
        while (L > (uint8)COL_LEFT_EDGE) {
            if (bmp_bit(bitmap, row, (uint8)(L - 1u)) == 0u) {
                break;
            }
            L--;
        }
        R = seed;
        while (R < (uint8)COL_RIGHT_EDGE) {
            if (bmp_bit(bitmap, row, (uint8)(R + 1u)) == 0u) {
                break;
            }
            R++;
        }
        hasL = (uint8)((L > (uint8)COL_LEFT_EDGE) ? 1u : 0u);
        hasR = (uint8)((R < (uint8)COL_RIGHT_EDGE) ? 1u : 0u);
        raw_w = (uint16)(R - L) + 1u;

        /* 4. 行宽比（相对标定半宽表） */
        exp_w = (uint16)g_param.half_width[row] * 2u;
        if (exp_w == 0u) {
            exp_w = 1u;
        }
        ratio = (uint16)((uint32)raw_w * 100u / (uint32)exp_w);
        if (ratio > max_ratio) {
            max_ratio = ratio;
        }
        if (row == near_row_ix) {
            near_ratio = ratio;
        }
        if (ratio >= g_param.cross_width_ratio_pct) {
            ft->wide_row_cnt++;
            ft->raw_wide_seen = 1;
        }
        /* 白段同时触及左右画面边缘：强宽行（十字/全白/坡道）标志 */
        if ((hasL == 0u) && (hasR == 0u)) {
            ft->wide_row_cnt++;
            ft->raw_wide_seen = 1;
        }
        if (ratio <= g_param.startline_width_ratio_pct) {
            ft->narrow_row_cnt++;
        }

        /* 5. 宽度可信检查：min_width + 容差带 100±tol% */
        width_ok = 1;
        if (raw_w < (uint16)g_param.line_min_width_px) {
            width_ok = 0;
        }
        if ((ratio + g_param.line_width_tol_pct) < 100u) {
            width_ok = 0;
        }
        if (ratio > (100u + (uint16)g_param.line_width_tol_pct)) {
            width_ok = 0;
        }

        /* 6. 边线判定 + 单边补线 / 宽窄行延续 */
        if ((hasL != 0u) && (hasR != 0u) && (width_ok != 0u)) {
            /* 双边可信：标准输出 */
            tr->leftline[row] = L;
            tr->rightline[row] = R;
            mid_calc = (int16)((int16)L + (int16)R) / 2;
            tr->midline[row] = clamp_col(mid_calc);

            /* 相邻真实行边线跳变（障碍特征） */
            if (prev_real_valid != 0u) {
                jump = abs_diff_u8(L, prev_L);
                if (jump > max_jump) {
                    max_jump = jump;
                }
                jump = abs_diff_u8(R, prev_R);
                if (jump > max_jump) {
                    max_jump = jump;
                }
            }
            prev_real_valid = 1;
            prev_L = L;
            prev_R = R;
            prev_mid = tr->midline[row];
            prev_mid_valid = 1;
            lost_streak = 0;
            ft->mid_valid_rows++;
            if (row >= (uint8)((int16)ROW_NEAR - (int16)g_param.line_lost_break)) {
                ft->near_valid_rows++;
            }
        } else if ((hasL != 0u) && (hasR == 0u)) {
            /* 右丢线：按标定半宽从左端补中线，右边线如实记丢线 */
            tr->leftline[row] = L;
            mid_calc = (int16)L + (int16)g_param.half_width[row];
            tr->midline[row] = clamp_col(mid_calc);
            tr->right_lost_cnt++;
            prev_mid = tr->midline[row];
            prev_mid_valid = 1;
            lost_streak = 0;
            ft->mid_valid_rows++;
            if (row >= (uint8)((int16)ROW_NEAR - (int16)g_param.line_lost_break)) {
                ft->near_valid_rows++;
            }
        } else if ((hasL == 0u) && (hasR != 0u)) {
            /* 左丢线：按标定半宽从右端补中线 */
            tr->rightline[row] = R;
            mid_calc = (int16)R - (int16)g_param.half_width[row];
            tr->midline[row] = clamp_col(mid_calc);
            tr->left_lost_cnt++;
            prev_mid = tr->midline[row];
            prev_mid_valid = 1;
            lost_streak = 0;
            ft->mid_valid_rows++;
            if (row >= (uint8)((int16)ROW_NEAR - (int16)g_param.line_lost_break)) {
                ft->near_valid_rows++;
            }
        } else {
            /* 双边丢线/宽行/窄行：中线沿上一有效行延续（十字/起跑线保持直行），
             * 边线如实记丢线，禁止伪造边线 */
            tr->left_lost_cnt++;
            tr->right_lost_cnt++;
            if (prev_mid_valid != 0u) {
                tr->midline[row] = prev_mid;
                ft->mid_valid_rows++;
                if (row >= (uint8)((int16)ROW_NEAR - (int16)g_param.line_lost_break)) {
                    ft->near_valid_rows++;
                }
                lost_streak = 0;
            } else {
                lost_streak++;
                if (lost_streak >= g_param.line_lost_break) {
                    break;
                }
                continue;
            }
        }

        /* 记录最远有效行 */
        if ((has_top == 0u) || (row < top_row)) {
            top_row = row;
            has_top = 1;
        }
    }

    /* ---------- 特征汇总 ---------- */
    ft->max_width_ratio_pct = max_ratio;
    ft->near_width_ratio_pct = near_ratio;
    ft->edge_jump_px = max_jump;
    ft->lost_left_near = tr->left_lost_cnt;
    ft->lost_right_near = tr->right_lost_cnt;
    if (tr->left_lost_cnt > tr->right_lost_cnt) {
        ft->strong_side = 1u;
    } else if (tr->right_lost_cnt > tr->left_lost_cnt) {
        ft->strong_side = 2u;
    } else {
        ft->strong_side = 0u;
    }

    /* ---------- 远端多帧加权斜率外推补线（AGENTS 一-8） ---------- */
    if (has_top != 0u) {
        /* 单帧斜率候选：最远有效行与其 nearer 方向最近有效行 */
        found_r2 = 0;
        r2 = top_row;
        for (row_i = (int16)(top_row + 1u);
             row_i <= (int16)ROW_NEAR && row_i <= (int16)(top_row + (uint8)g_param.line_fill_max_lost);
             row_i++) {
            if (tr->midline[row_i] != LINE_LOST) {
                r2 = (uint8)row_i;
                found_r2 = 1;
                break;
            }
        }
        if (found_r2 != 0u) {
            delta_px = (int16)tr->midline[top_row] - (int16)tr->midline[r2];
            denom_px = (int16)r2 - (int16)top_row;
            if (denom_px <= 0) {
                denom_px = 1;
            }
            slope_now = (int16)(delta_px / denom_px);
            /* 0.6/0.2/0.2 加权（禁用单帧斜率） */
            slope_final = (int16)(((int32)slope_now * SLOPE_W_NOW
                                 + (int32)s_slope_h0 * SLOPE_W_HIS1
                                 + (int32)s_slope_h1 * SLOPE_W_HIS2) / SLOPE_DEN);
            s_slope_h1 = s_slope_h0;
            s_slope_h0 = slope_now;
        } else {
            slope_final = s_slope_h0;
        }

        /* 向远处（row 递减）按加权斜率外推，最多 fill_limit 行 */
        ext_mid = (int16)tr->midline[top_row];
        last_filled_row = top_row;
        fill_cnt = 0;
        for (row_i = (int16)top_row - 1; row_i >= (int16)ROW_FAR; row_i--) {
            if (fill_cnt >= fill_limit) {
                break;
            }
            row = (uint8)row_i;
            if (tr->midline[row] != LINE_LOST) {
                last_filled_row = row;
                continue;
            }
            ext_mid = (int16)(ext_mid - slope_final);
            tr->midline[row] = clamp_col(ext_mid);
            ext_mid = (int16)tr->midline[row];
            last_filled_row = row;
            fill_cnt++;
        }
        tr->top_row = last_filled_row;
    } else {
        tr->top_row = ROW_NEAR;
    }

    /* ---------- 有效性：近端窗口存在可信中线才发布 ---------- */
    if ((has_top != 0u) && (ft->near_valid_rows > 0u) && (ft->mid_valid_rows > 0u)) {
        tr->valid = 1u;
    } else {
        tr->valid = 0u;
    }

    /* ---------- 保存本帧中线供下一帧 seed ---------- */
    for (row = 0; row < IMG_H; row++) {
        s_prev_mid[row] = tr->midline[row];
    }
}

/* 搜线专用复位（perception_reset 调用；清零跨帧历史避免脏斜率） */
void findline_reset(void)
{
    uint8 row = 0;

    for (row = 0; row < IMG_H; row++) {
        s_prev_mid[row] = LINE_LOST;
    }
    s_slope_h0 = 0;
    s_slope_h1 = 0;
}
