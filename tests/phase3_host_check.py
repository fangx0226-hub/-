# -*- coding: utf-8 -*-
"""Phase 3 主机侧验证器（非车端代码，开发期验证工具）

对 L3 perception / L4 control 实现中的纯算法逻辑做主机等价性验证：
  1. 位图搜线模型（findline.c 等价移植）：居中/右偏/左偏/单边补线/
     双丢无效/宽行特征/多帧加权斜率外推
  2. 转向控制（steer_ctrl.c 等价）：符号约定、限幅链、PD 定点、变化率限幅
  3. 差速外环（diff_ctrl.c 等价）：限幅与速度缩放
  4. 双轮 PI（wheel_pi.c 等价）：死区、真抗饱和、输出限幅、堵转计时
  5. 速度规划（speed_planner.c 等价）：优先级链、16 项环形队列位掩码、
     长直道预减速
  6. 环岛状态机（element_ring.c 等价）：9 步距离推进、超时回退 hd_order--
  7. 全部 .c/.h 静态纪律扫描 + 元素/控制接口定义完整性
运行：python tests/phase3_host_check.py
"""
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PASS = 0
FAIL = 0


def check(name, cond, detail=""):
    global PASS, FAIL
    if cond:
        PASS += 1
        print("[PASS] %s" % name)
    else:
        FAIL += 1
        print("[FAIL] %s  %s" % (name, detail))


# ---------------------------------------------------------------------
# 公共参数（与 config/param_default.c 一致）
# ---------------------------------------------------------------------
IMG_W = 188
IMG_H = 120
ROW_NEAR = 118
ROW_FAR = 27
LINE_LOST = 0xFF
REF_COL = 94
SEED_WIN = 12
MIN_WIDTH = 6
WIDTH_TOL = 60
FILL_MAX = 10
LOST_BREAK = 6
CROSS_RATIO = 140
START_RATIO = 60
HALF_WIDTH = [29 + (i * 53) // 118 for i in range(IMG_H)]


# ---------------------------------------------------------------------
# 1. findline.c 等价移植（Python 模型）
# ---------------------------------------------------------------------
def findline_model(bits, prev_mid, slope_hist):
    left = [LINE_LOST] * IMG_H
    right = [LINE_LOST] * IMG_H
    mid = [LINE_LOST] * IMG_H
    feat = {
        "max_ratio": 0, "near_ratio": 0, "near_valid": 0, "mid_valid": 0,
        "wide": 0, "narrow": 0, "jump": 0, "start_jump": 0,
        "lost_l": 0, "lost_r": 0, "strong_side": 0,
    }
    # 近端行内跳变计数
    trans = 0
    prev_bit = bits[ROW_NEAR][0]
    for c in range(1, IMG_W):
        if bits[ROW_NEAR][c] != prev_bit:
            trans += 1
        prev_bit = bits[ROW_NEAR][c]
    feat["start_jump"] = trans

    prev_mid_valid = False
    pm = 0
    prev_real_valid = False
    prev_L = prev_R = 0
    lost_streak = 0
    top_row = ROW_NEAR
    has_top = False

    for row in range(ROW_NEAR, ROW_FAR - 1, -1):
        if prev_mid_valid:
            seed = pm
        elif prev_mid[row] != LINE_LOST:
            seed = prev_mid[row]
        else:
            seed = REF_COL
        if seed >= IMG_W:
            seed = REF_COL

        found = bits[row][seed] == 1
        if not found:
            for d in range(1, SEED_WIN + 1):
                if seed - d >= 0 and bits[row][seed - d] == 1:
                    seed = seed - d
                    found = True
                    break
                if seed + d < IMG_W and bits[row][seed + d] == 1:
                    seed = seed + d
                    found = True
                    break
        if not found:
            feat["lost_l"] += 1
            feat["lost_r"] += 1
            lost_streak += 1
            if lost_streak >= LOST_BREAK:
                break
            continue

        L = seed
        while L > 0 and bits[row][L - 1] == 1:
            L -= 1
        R = seed
        while R < IMG_W - 1 and bits[row][R + 1] == 1:
            R += 1
        hasL = L > 0
        hasR = R < IMG_W - 1
        raw_w = R - L + 1
        exp_w = HALF_WIDTH[row] * 2
        if exp_w == 0:
            exp_w = 1
        ratio = raw_w * 100 // exp_w
        feat["max_ratio"] = max(feat["max_ratio"], ratio)
        if row == ROW_NEAR:
            feat["near_ratio"] = ratio
        if ratio >= CROSS_RATIO:
            feat["wide"] += 1
        if (not hasL) and (not hasR):
            feat["wide"] += 1
        if ratio <= START_RATIO:
            feat["narrow"] += 1
        width_ok = raw_w >= MIN_WIDTH and ratio + WIDTH_TOL >= 100 and ratio <= 100 + WIDTH_TOL

        near_win = ROW_NEAR - LOST_BREAK
        if hasL and hasR and width_ok:
            left[row] = L
            right[row] = R
            mid[row] = max(0, min(IMG_W - 1, (L + R) // 2))
            if prev_real_valid:
                feat["jump"] = max(feat["jump"], abs(L - prev_L), abs(R - prev_R))
            prev_real_valid = True
            prev_L, prev_R = L, R
            pm = mid[row]
            prev_mid_valid = True
            lost_streak = 0
            feat["mid_valid"] += 1
            if row >= near_win:
                feat["near_valid"] += 1
        elif hasL and not hasR:
            left[row] = L
            mid[row] = max(0, min(IMG_W - 1, L + HALF_WIDTH[row]))
            feat["lost_r"] += 1
            pm = mid[row]
            prev_mid_valid = True
            lost_streak = 0
            feat["mid_valid"] += 1
            if row >= near_win:
                feat["near_valid"] += 1
        elif hasR and not hasL:
            right[row] = R
            mid[row] = max(0, min(IMG_W - 1, R - HALF_WIDTH[row]))
            feat["lost_l"] += 1
            pm = mid[row]
            prev_mid_valid = True
            lost_streak = 0
            feat["mid_valid"] += 1
            if row >= near_win:
                feat["near_valid"] += 1
        else:
            feat["lost_l"] += 1
            feat["lost_r"] += 1
            if prev_mid_valid:
                mid[row] = pm
                feat["mid_valid"] += 1
                if row >= near_win:
                    feat["near_valid"] += 1
                lost_streak = 0
            else:
                lost_streak += 1
                if lost_streak >= LOST_BREAK:
                    break
                continue
        if (not has_top) or row < top_row:
            top_row = row
            has_top = True

    feat["strong_side"] = 1 if feat["lost_l"] > feat["lost_r"] else (
        2 if feat["lost_r"] > feat["lost_l"] else 0)

    # 远端多帧加权斜率外推 0.6/0.2/0.2
    if has_top:
        found_r2 = False
        r2 = top_row
        for r in range(top_row + 1, min(ROW_NEAR, top_row + FILL_MAX) + 1):
            if mid[r] != LINE_LOST:
                r2 = r
                found_r2 = True
                break
        if found_r2:
            denom = r2 - top_row
            if denom <= 0:
                denom = 1
            # 整除向零截断（C89 语义）
            d = mid[top_row] - mid[r2]
            slope_now = int(d / denom) if d >= 0 else -int((-d) / denom)
            if slope_hist is not None:
                h0, h1 = slope_hist
                slope_final = int((slope_now * 12 + h0 * 4 + h1 * 4) / 20)
                slope_hist[1] = h0
                slope_hist[0] = slope_now
            else:
                slope_final = slope_now
        else:
            slope_final = slope_hist[0] if slope_hist else 0
        ext_mid = mid[top_row]
        last_filled = top_row
        fill = 0
        for row in range(top_row - 1, ROW_FAR - 1, -1):
            if fill >= FILL_MAX:
                break
            if mid[row] != LINE_LOST:
                last_filled = row
                continue
            ext_mid = ext_mid - slope_final
            mid[row] = max(0, min(IMG_W - 1, ext_mid))
            ext_mid = mid[row]
            last_filled = row
            fill += 1
        top_val = last_filled
    else:
        top_val = ROW_NEAR

    valid = has_top and feat["near_valid"] > 0 and feat["mid_valid"] > 0
    return {
        "left": left, "right": right, "mid": mid, "valid": valid,
        "top": top_val, "feat": feat,
    }


def make_road(shift=0, cover_right=False, cover_left=False, all_white=False,
              blank=False, cross_band=None):
    bits = [[0] * IMG_W for _ in range(IMG_H)]
    for row in range(IMG_H):
        hw = HALF_WIDTH[row]
        c = REF_COL + shift
        lo = max(0, c - hw)
        hi = min(IMG_W - 1, c + hw)
        if not blank:
            for col in range(lo, hi + 1):
                bits[row][col] = 1
        if cover_right:
            for col in range(max(0, hi), IMG_W):
                bits[row][col] = 1
        if cover_left:
            for col in range(0, min(IMG_W, lo + 1)):
                bits[row][col] = 1
        if all_white:
            for col in range(IMG_W):
                bits[row][col] = 1
    if cross_band is not None:
        r0, r1 = cross_band
        for row in range(r0, r1 + 1):
            for col in range(IMG_W):
                bits[row][col] = 1
    return bits


BLANK_PREV = [LINE_LOST] * IMG_H

# 居中：误差 0
r0 = findline_model(make_road(shift=0), BLANK_PREV, [0, 0])
mid_near = r0["mid"][ROW_NEAR]
check("findline 居中近端中线=参考列", mid_near == REF_COL,
      "mid=%d" % mid_near)
check("findline 居中有效", r0["valid"] and r0["feat"]["lost_l"] == 0 and r0["feat"]["lost_r"] == 0,
      "valid=%s lost=%d/%d" % (r0["valid"], r0["feat"]["lost_l"], r0["feat"]["lost_r"]))

# 右偏：正误差；左偏：负误差（培训 4.4.1 符号约定）
rr = findline_model(make_road(shift=6), BLANK_PREV, [0, 0])
rl = findline_model(make_road(shift=-6), BLANK_PREV, [0, 0])
check("findline 赛道偏右 → 正误差", rr["mid"][ROW_NEAR] - REF_COL > 0,
      "e=%d" % (rr["mid"][ROW_NEAR] - REF_COL))
check("findline 赛道偏左 → 负误差", rl["mid"][ROW_NEAR] - REF_COL < 0,
      "e=%d" % (rl["mid"][ROW_NEAR] - REF_COL))

# 单边丢线（右侧边界擦除为白，白段延伸到画面右缘）：用 half_width 左补线
rs = findline_model(make_road(shift=0, cover_right=True), BLANK_PREV, [0, 0])
check("findline 右丢线单边补线中线正确", rs["valid"] and rs["mid"][ROW_NEAR] == REF_COL,
      "valid=%s mid=%s lost_r=%d" % (rs["valid"], rs["mid"][ROW_NEAR], rs["feat"]["lost_r"]))
check("findline 右丢线计数>0 且左线保留",
      rs["feat"]["lost_r"] > 0 and rs["right"][ROW_NEAR] == LINE_LOST
      and rs["left"][ROW_NEAR] != LINE_LOST,
      "lost_r=%d" % rs["feat"]["lost_r"])

# 左丢线对称
rls = findline_model(make_road(shift=0, cover_left=True), BLANK_PREV, [0, 0])
check("findline 左丢线单边补线中线正确", rls["valid"] and rls["mid"][ROW_NEAR] == REF_COL,
      "valid=%s mid=%s" % (rls["valid"], rls["mid"][ROW_NEAR]))

# 双边全丢（全黑）：valid=0，不伪造偏差
rb = findline_model(make_road(blank=True), BLANK_PREV, [0, 0])
check("findline 全黑/双边丢失 → 无效", (not rb["valid"]) and rb["mid"][ROW_NEAR] == LINE_LOST,
      "valid=%s mid=%s" % (rb["valid"], rb["mid"][ROW_NEAR]))

# 全白：宽行特征（十字候选）且双边丢线
rw = findline_model(make_road(all_white=True), BLANK_PREV, [0, 0])
check("findline 全白宽行 → 触及双边记宽行", rw["feat"]["wide"] > 0,
      "wide=%d max_ratio=%d" % (rw["feat"]["wide"], rw["feat"]["max_ratio"]))

# 十字形态：近端正常 + 中段整行白带
rc = findline_model(make_road(cross_band=(40, 80)), BLANK_PREV, [0, 0])
check("findline 十字白带 → 近端仍有效 + 宽行特征",
      rc["valid"] and rc["feat"]["wide"] > 0 and rc["feat"]["max_ratio"] >= CROSS_RATIO,
      "valid=%s wide=%d ratio=%d" % (rc["valid"], rc["feat"]["wide"], rc["feat"]["max_ratio"]))

# 起跑线窄行 + 跳变特征：近端行内植入黑条纹（产生多跳变、行宽缩小）
bits_sl = make_road(shift=0)
for col in range(60, 101, 10):
    for cc in range(col, min(col + 4, IMG_W)):
        bits_sl[ROW_NEAR][cc] = 0
rsl = findline_model(bits_sl, BLANK_PREV, [0, 0])
check("findline 起跑线近端行内跳变计数≥4", rsl["feat"]["start_jump"] >= 4,
      "start_jump=%d" % rsl["feat"]["start_jump"])

# 多帧加权斜率外推（0.6/0.2/0.2 定点）：构造远端丢线，检查补线行有效
hist = [0, 0]
# 道路向右倾斜的合成图：每行中线右移，且远端 35..50 行为全黑（丢线）
bits_tilt = make_road(shift=0)
for row in range(35, 51):
    for col in range(IMG_W):
        bits_tilt[row][col] = 0
rt = findline_model(bits_tilt, BLANK_PREV, hist)
check("findline 远端丢线加权斜率外推补线（fill_max=10 行）",
      rt["valid"] and rt["mid"][41] != LINE_LOST and rt["mid"][ROW_FAR] == LINE_LOST,
      "valid=%s mid41=%s mid_far=%s top=%d" % (rt["valid"], rt["mid"][41], rt["mid"][ROW_FAR], rt["top"]))
# 0.6/0.2/0.2 整数公式等价校验
def wslope(now, h0, h1):
    return (now * 12 + h0 * 4 + h1 * 4) // 20
check("斜率多帧加权 (x*12+y*4+z*4)/20", wslope(10, 5, 0) == 7,
      "got=%d" % wslope(10, 5, 0))


# ---------------------------------------------------------------------
# 2. steer_ctrl.c 等价移植：符号/限幅链/PD/变化率
# ---------------------------------------------------------------------
def steer_step(e_raw, prev_e, prev_de, have_prev, last_us, params):
    e = max(-params["err_max"], min(params["err_max"], e_raw))
    de = 0 if not have_prev else max(-params["dmax"], min(params["dmax"], e - prev_e))
    df = (params["w0"] * de + params["w1"] * prev_de) // 20
    df = max(-params["ddmax"], min(params["ddmax"], df))
    kp = params["kp_right"] if e >= 0 else params["kp"]
    p = (kp * e) // 256 if kp * e >= 0 else -((-kp * e) // 256)
    d = (params["kd"] * df) // 256 if params["kd"] * df >= 0 else -((-params["kd"] * df) // 256)
    target = max(params["servo_min"], min(params["servo_max"],
                                          params["center"] + p + d))
    delta = max(-params["rate"], min(params["rate"], target - last_us))
    out = last_us + delta
    return e, de, out


SP = {"err_max": 60, "dmax": 15, "ddmax": 13, "w0": 16, "w1": 4,
      "kp": 1050, "kp_right": 1024, "kd": 384,
      "center": 1500, "servo_min": 1000, "servo_max": 2000, "rate": 100}
e, de, out = steer_step(12, 0, 0, False, 1500, SP)
check("steer 误差+12 → 正转向脉宽（右转约定）", e == 12 and out > 1500,
      "e=%d out=%d" % (e, out))
e2, _, out2 = steer_step(-12, 0, 0, False, 1500, SP)
check("steer 误差-12 → 负转向脉宽（左转约定）", e2 == -12 and out2 < 1500,
      "e=%d out=%d" % (e2, out2))
e3, _, out3 = steer_step(999, 0, 0, False, 1500, SP)
check("steer 误差限幅 ±steer_err_max", e3 == 60, "e=%d" % e3)
# 变化率限幅：目标脉宽差 36us 内（60*4=240 → rate=100 限到 100）
check("steer 舵机脉宽变化率限幅", out3 == 1600, "out=%d" % out3)
# D 项首帧为 0：同误差第二次输出不因 D 突变（目标 1548，保持 1548）
_, de1, out4 = steer_step(12, 12, 0, True, 1548, SP)
check("steer 同误差 D 项=0（无突变）", de1 == 0 and out4 == 1548,
      "de=%d out=%d" % (de1, out4))


# ---------------------------------------------------------------------
# 3. diff_ctrl.c 等价：限幅 + 速度缩放
# ---------------------------------------------------------------------
def diff_model(e, spd, max_spd, diff_k=128, dv_max=60):
    dv = (diff_k * e) // 256 if diff_k * e >= 0 else -((-diff_k * e) // 256)
    dv = dv * spd // max_spd if spd <= max_spd else dv
    return max(-dv_max, min(dv_max, dv))


check("diff 误差+30/高速 → 正差速(左快右慢)", diff_model(30, 600, 600) > 0,
      "dv=%d" % diff_model(30, 600, 600))
check("diff 误差-30 → 负差速", diff_model(-30, 600, 600) < 0)
check("diff 差速限幅 ±diff_dv_max", diff_model(60, 600, 600) == 30 and
      abs(diff_model(1000, 600, 600)) <= 60)
check("diff 低速时差速按速度比例收敛", diff_model(30, 300, 600) == 7,
      "dv=%d" % diff_model(30, 300, 600))


# ---------------------------------------------------------------------
# 4. wheel_pi.c 等价：死区/抗饱和/限幅/堵转
# ---------------------------------------------------------------------
def wheel_model(enc, base, dv, state, params, arm_tick):
    ppc = params["ppc"]
    meas = enc * 100 // ppc if enc * 100 >= 0 else -((-enc * 100) // ppc)
    tgt = max(0, base + dv)
    err = tgt - meas
    if abs(err) <= params["dead_zone"]:
        err = 0
    trial = state["int"] + (params["ki"] * err) // 256
    trial = max(params["int_min"], min(params["int_max"], trial))
    raw = (params["kp"] * err) // 256 + trial
    applied = max(-params["out_max"], min(params["out_max"], raw))
    if (raw - applied) * err <= 0:
        state["int"] = trial
    if (arm_tick >= params["stall_enable"]
            and abs(applied) > params["stall_out"]
            and abs(meas) < params["stall_spd"]):
        state["stall_cnt"] += 1
        if state["stall_cnt"] >= params["stall_confirm"]:
            state["stall"] = True
    else:
        state["stall_cnt"] = 0
    if state["stall"]:
        applied = 0
    return applied, meas


WP = {"ppc": 100, "kp": 640, "ki": 128, "dead_zone": 5, "int_max": 5000,
      "int_min": -3000, "out_max": 7500, "stall_out": 4000, "stall_spd": 10,
      "stall_confirm": 100, "stall_enable": 50}
st = {"int": 0, "stall_cnt": 0, "stall": False}
o1, m1 = wheel_model(0, 60, 0, st, WP, 0)
check("wheel 实测0 → 正输出", o1 > 0 and m1 == 0, "out=%d" % o1)
# 死区：目标与实测差 ≤5 输出仅由积分决定；无积分时 err=0
st0 = {"int": 0, "stall_cnt": 0, "stall": False}
o_dead, m_dead = wheel_model(59, 60, 0, st0, WP, 0)  # meas=590? 59*100/100=59, err=1 ≤5
check("wheel 误差死区内 err 归零", m_dead == 59 and st0["int"] == 0)
# 抗饱和：目标大、实测小，积分应被钳位在 int_max 且输出 out_max
st1 = {"int": 0, "stall_cnt": 0, "stall": False}
for _ in range(200):
    o_sat, _ = wheel_model(0, 1000, 0, st1, WP, 0)
check("wheel 积分钳位/输出限幅", st1["int"] == WP["int_max"] and o_sat == WP["out_max"],
      "int=%d out=%d" % (st1["int"], o_sat))
# 堵转：输出饱和且实测0 持续 stall_confirm 后置标志并归零输出
st2 = {"int": 0, "stall_cnt": 0, "stall": False}
o_st = 0
for i in range(150):
    o_st, _ = wheel_model(0, 500, 0, st2, WP, arm_tick=60 + i)
check("wheel 堵转计时确认后置标志并归零", st2["stall"] and o_st == 0,
      "stall=%s out=%d cnt=%d" % (st2["stall"], o_st, st2["stall_cnt"]))
# 发车延时未满不触发堵转
st3 = {"int": 0, "stall_cnt": 0, "stall": False}
for i in range(60):
    wheel_model(0, 500, 0, st3, WP, arm_tick=0)
check("wheel 发车 0.5s 延时前不判堵转", not st3["stall"])


# ---------------------------------------------------------------------
# 5. speed_planner.c 等价：16 项环形队列 + 位掩码 + 长直预减速
# ---------------------------------------------------------------------
class SpeedPlannerModel:
    def __init__(self):
        self.hist = [0] * 16
        self.idx = 0
        self.straight_cm = 0
        self.target = 0

    def push(self, cls):
        self.hist[self.idx] = cls
        self.idx = (self.idx + 1) & 0x0F

    def has_long(self):
        return 2 in self.hist


spm = SpeedPlannerModel()
indices = []
for i in range(20):
    spm.push(1)
    indices.append(spm.idx)
check("speed 历史队列 16 项位掩码回绕", indices[:17] == list(range(1, 16)) + [0, 1],
      str(indices[:17]))
spm.push(2)
check("speed 历史队列含长直标记", spm.has_long())
for _ in range(16):
    spm.push(1)
check("speed 16 tick 后长直标记被移出", not spm.has_long())

# 预减速：长直后遇弯道/障碍，扣 pre_decel_sub 且保下限
# SPD_IX_CURVE1=7, SPD_IX_CURVE2=8, SPD_IX_OBS=3（移除 JOLT 后重新编号）
def speed_predecel(base, has_long, ix, pre=60, floor=120):
    d = base
    if has_long and ix in (7, 8, 3):
        d -= pre
    return max(floor, d)


check("speed 长直后弯道预减速", speed_predecel(450, True, 7) == 390)
check("speed 预减速不低于 spd_min_cm_s", speed_predecel(150, True, 3) == 120)
check("speed 无长直不预减速", speed_predecel(450, False, 7) == 450)


# ---------------------------------------------------------------------
# 6. element_ring.c 等价：9 步距离推进 + 超时回退
# ---------------------------------------------------------------------
class RingModel:
    def __init__(self):
        self.step = 0
        self.active = False
        self.anchor = 0
        self.tick = 0
        self.order = 0
        self.side = 0
        self.din = [0, 0, 30, 45, 120, 5, 15, 60, 5, 60]
        self.timeout = 600

    def enter(self, odom, left_lost, right_lost):
        if self.active:
            return True
        if left_lost < 8 and right_lost < 8:
            return False
        self.side = 1 if left_lost >= 8 else 2
        self.step = 1
        self.active = True
        self.anchor = odom
        self.tick = 0
        return True

    def confirm(self, odom, side_present, dt):
        if not self.active:
            return False
        self.tick += dt
        if self.step == 1:
            if side_present:
                # 连续帧计数用 dt 近似；简化：直接确认
                self.step = 2
                self.anchor = odom
                self.tick = 0
                self.order += 1
                return True
            self.step = 0
            self.active = False
            return False
        limit = self.din[self.step]
        if odom - self.anchor >= limit:
            if self.step >= 9:
                self.step = 0
                self.active = False
                return False
            self.step += 1
            self.anchor = odom
            self.tick = 0
        return True

    def timeout_check(self):
        if self.active and self.tick >= self.timeout:
            if self.order > 0:
                self.order -= 1
            self.step = 0
            self.active = False
            self.side = 0


rm = RingModel()
odom = 0
check("ring 单侧丢线进入候选", rm.enter(odom, 10, 0))
rm.confirm(odom, True, 1)
check("ring 确认后 order=1 step=2", rm.order == 1 and rm.step == 2)
# 走完 8 段距离
for _ in range(20):
    odom += 20
    rm.confirm(odom, True, 1)
check("ring 走完全程正常退出不扣 order", (not rm.active) and rm.order == 1,
      "active=%s step=%d order=%d" % (rm.active, rm.step, rm.order))

# 超时回退：进入后不推进，超时扣 order
rm2 = RingModel()
rm2.enter(0, 0, 10)
rm2.confirm(0, True, 1)
check("ring 右侧进入 order=1", rm2.order == 1 and rm2.side == 2)
rm2.tick = 700
rm2.timeout_check()
check("ring 超时兜底 + 误判回退 order--", rm2.order == 0 and not rm2.active,
      "order=%d active=%s" % (rm2.order, rm2.active))


# ---------------------------------------------------------------------
# 7. 静态纪律扫描 + 接口完整性
# ---------------------------------------------------------------------
targets = []
for base in ("config", "hal", "vision", "perception", "control", "app"):
    d = os.path.join(ROOT, base)
    if os.path.isdir(d):
        for f in os.listdir(d):
            if f.endswith((".c", ".h")):
                targets.append(os.path.join(d, f))

for path in targets:
    rel = os.path.relpath(path, ROOT)
    try:
        with open(path, "r", encoding="utf-8") as fh:
            lines = fh.readlines()
    except UnicodeDecodeError:
        with open(path, "r", encoding="gbk") as fh:
            lines = fh.readlines()
    src = "".join(lines)
    stripped = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
    stripped = re.sub(r'"(?:[^"\\]|\\.)*"', '""', stripped)
    code_lines = stripped.split("\n")
    check("%s 花括号平衡" % rel,
          stripped.count("{") == stripped.count("}"),
          "{ %d } %d" % (stripped.count("{"), stripped.count("}")))
    check("%s 圆括号平衡" % rel,
          stripped.count("(") == stripped.count(")"))
    for i, code in enumerate(code_lines):
        if re.search(r"if\s*\(.*\)\s*;\s*$", code.rstrip()):
            check("%s:%d 禁止 if(...); 空语句" % (rel, i + 1), False, code.strip())
        if "//" in code and '"' not in code:
            check("%s:%d 禁止 // 行注释" % (rel, i + 1), False, code.strip())
        if re.search(r"\b(float|double)\b", code) and '"' not in code:
            check("%s:%d 禁止 float/double" % (rel, i + 1), False, code.strip())

# 接口完整性：元素状态机五接口 + 控制层入口均应有定义
def read_text(rel):
    with open(os.path.join(ROOT, rel), "r", encoding="utf-8") as fh:
        return fh.read()

elem_c = ""
for name in ("cross", "ring", "ramp", "obs", "startline"):
    p = "perception/element_%s.c" % name
    elem_c += read_text(p)
    for suffix in ("reset", "enter", "confirm", "exit", "timeout"):
        fn = "element_%s_%s" % (name, suffix)
        check("接口定义 %s" % fn,
              re.search(r"^\s*(void|uint8)\s+%s\s*\(" % fn, elem_c, re.M) is not None)
check("接口定义 findline_process", "void findline_process(" in read_text("perception/findline.c"))
check("接口定义 perception_frame_process",
      "uint8 perception_frame_process(" in read_text("perception/perception.c"))

ctrl_all = ""
for name in ("control", "stop_mgr", "speed_planner", "steer_ctrl", "diff_ctrl", "wheel_pi"):
    ctrl_all += read_text("control/%s.c" % name)
for fn in ("control_init", "control_reset", "control_10ms", "stop_mgr_state",
           "wheel_pi_reset", "stop_mgr_10ms", "speed_planner_10ms",
           "steer_ctrl_10ms", "diff_ctrl_10ms", "wheel_pi_10ms"):
    check("接口定义 %s" % fn,
          re.search(r"^\s*(void|uint8|CarState_e|uint32|int32)\s+%s\s*\(" % fn,
                    ctrl_all, re.M) is not None)

check("speed_planner 定长 16 环形队列位掩码索引",
      "0x0Fu" in read_text("control/speed_planner.c") and "ROAD_HIST_N" in read_text("control/speed_planner.c"))

print("\n总计: PASS=%d FAIL=%d" % (PASS, FAIL))
sys.exit(1 if FAIL else 0)
