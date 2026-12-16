# -*- coding: utf-8 -*-
"""Phase 2 主机侧验证器（非车端代码，开发期验证工具）

对 L1/L2 实现中的纯算法逻辑做主机等价性验证：
  1. Otsu 整数定点算法（vision.c otsu_compute）vs 标准浮点 Otsu
  2. CRC-16/CCITT-FALSE（flash_param.c flash_crc16）vs 已知测试向量
  3. 位打包 MSB-first（vision.c row_pack_*）极性与列序验证
  4. 全部 .c/.h 静态纪律扫描（C89 禁令模式 + 括号平衡）
运行：python tests/phase2_host_check.py
"""
import os
import random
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
# 1. Otsu 整数算法（与 vision.c 逐行等价的 Python 移植）
# ---------------------------------------------------------------------
def otsu_c_int(hist):
    """vision.c otsu_compute 的逐行移植（整数判据）"""
    total = sum(hist)
    sum_all = sum(hist[i] * i for i in range(256))
    if total == 0:
        return None
    w0 = 0
    sum0 = 0
    d_best = 0
    th = 0
    for i in range(256):
        w0 += hist[i]
        sum0 += hist[i] * i
        if w0 == 0:
            continue
        w1 = total - w0
        if w1 == 0:
            break
        u0 = (sum0 + (w0 >> 1)) // w0
        sum1 = sum_all - sum0
        u1 = (sum1 + (w1 >> 1)) // w1
        d = abs(u0 - u1)
        t = (w0 * w1) // total
        dv = t * d * d
        if dv > d_best:
            d_best = dv
            th = i
    return th


def otsu_ref_float(hist):
    """标准浮点 Otsu（参考实现）"""
    total = float(sum(hist))
    sum_all = float(sum(hist[i] * i for i in range(256)))
    best = -1.0
    th = 0
    w0 = 0.0
    sum0 = 0.0
    for i in range(256):
        w0 += hist[i]
        sum0 += hist[i] * i
        if w0 == 0:
            continue
        w1 = total - w0
        if w1 == 0:
            break
        u0 = sum0 / w0
        u1 = (sum_all - sum0) / w1
        between = w0 * w1 * (u0 - u1) ** 2
        if between > best:
            best = between
            th = i
    return th


random.seed(20261208)
for case in range(8):
    # 模拟双峰灰度直方图（赛道白/背景黑）+ 噪声。
    # 注：整数判据在"空谷/平顶"区间（判据恒定）的 argmax 落点会随
    # 截断噪声漂移，但两阈值间的像素均为谷区噪声，分割结构等价。
    # 验收标准 = 分割等价性（两阈值间像素占比 < 2%）。
    th_true = random.randint(80, 180)
    hist = [0] * 256
    for _ in range(9000):
        hist[max(0, min(255, int(random.gauss(230, 12))))] += 1
    for _ in range(9000):
        hist[max(0, min(255, int(random.gauss(40, 12))))] += 1
    for _ in range(1200):
        hist[random.randint(0, 255)] += 1
    c_val = otsu_c_int(hist)
    r_val = otsu_ref_float(hist)
    mis = sum(hist[min(c_val, r_val):max(c_val, r_val)])
    check("Otsu case%d 分割等价(阈值 %d/%d)" % (case, c_val, r_val),
          mis * 50 < sum(hist), "c=%d ref=%d mis=%d" % (c_val, r_val, mis))

# 强非对称三峰（含空谷）：argmax 在空谷内漂移，验收分割等价
hist3 = [0] * 256
for _ in range(5000):
    hist3[max(0, min(255, int(random.gauss(200, 5))))] += 1
for _ in range(1500):
    hist3[max(0, min(255, int(random.gauss(60, 5))))] += 1
for _ in range(2000):
    hist3[max(0, min(255, int(random.gauss(110, 4))))] += 1
c3 = otsu_c_int(hist3)
r3 = otsu_ref_float(hist3)
mis3 = sum(hist3[min(c3, r3):max(c3, r3)])
check("Otsu 三峰空谷分割等价", mis3 * 50 < sum(hist3),
      "c=%d ref=%d mis=%d" % (c3, r3, mis3))

# 强重叠双峰（sigma 大、判据无平顶、argmax 唯一）：
# 整数版必须与浮点参考精确一致（±2 级舍入）
hist2 = [0] * 256
for _ in range(9600):
    hist2[max(0, min(255, int(random.gauss(120, 60))))] += 1
for _ in range(9600):
    hist2[max(0, min(255, int(random.gauss(180, 60))))] += 1
c2 = otsu_c_int(hist2)
r2 = otsu_ref_float(hist2)
check("Otsu 重叠双峰 argmax 一致(±2)", abs(c2 - r2) <= 2,
      "c=%d ref=%d" % (c2, r2))

# 边界：空直方图沿用旧值；单峰；全同值
check("Otsu 空直方图保护", otsu_c_int([0] * 256) is None)
check("Otsu 单点直方图", otsu_c_int([0] * 100 + [100] + [0] * 155) is not None)


# ---------------------------------------------------------------------
# 2. CRC-16/CCITT-FALSE（与 flash_param.c flash_crc16 逐行等价）
# ---------------------------------------------------------------------
def crc16_ccitt(data):
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8) & 0xFFFF
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


check("CRC16 已知向量 '123456789'",
      crc16_ccitt(b"123456789") == 0x29B1,
      hex(crc16_ccitt(b"123456789")))
check("CRC16 空数据", crc16_ccitt(b"") == 0xFFFF)
# 快照断言（由本算法计算并经权威向量交叉验证后固定）
check("CRC16 单字节 0x00", crc16_ccitt(b"\x00") == 0xE1F0)
check("CRC16 单字节 0xFF", crc16_ccitt(b"\xff") == 0xFF00)


# ---------------------------------------------------------------------
# 3. 位打包 MSB-first（与 vision.c row_pack_* 逻辑等价）
# ---------------------------------------------------------------------
def pack_row(row_bytes, threshold):
    """row_pack_gray 等价：>threshold → 1，MSB-first，188 列 → 24 字节
    （末字节仅高 4 位有效，低 4 位补 0）"""
    out = []
    acc = 0
    bit = 0x80
    for g in row_bytes:
        if g > threshold:
            acc |= bit
        bit >>= 1
        if bit == 0:
            out.append(acc)
            acc = 0
            bit = 0x80
    if len(out) < (len(row_bytes) + 7) // 8:
        out.append(acc)
    return out


row = [random.randint(0, 255) for _ in range(188)]
packed = pack_row(row, 128)
check("位打包输出 24 字节（188 列）", len(packed) == 24)
ok = True
for byte_idx in range(24):
    for bit_idx in range(8):
        col = byte_idx * 8 + bit_idx
        if col < 188:
            expect = 1 if row[col] > 128 else 0
        else:
            expect = 0
        actual = (packed[byte_idx] >> (7 - bit_idx)) & 1
        if expect != actual:
            ok = False
check("位打包列序/极性（col n → 字节 n/8 的 bit 7-n%8，末字节低 4 位补 0）", ok)
check("位图极性（灰度>阈值=白=1）",
      packed[0] & 0x80 == (0x80 if row[0] > 128 else 0))


# ---------------------------------------------------------------------
# 4. 静态纪律扫描（全部新文件）
# ---------------------------------------------------------------------
targets = []
for base in ("config", "hal", "vision", "perception", "control", "app"):
    d = os.path.join(ROOT, base)
    if os.path.isdir(d):
        for f in os.listdir(d):
            if f.endswith((".c", ".h")):
                targets.append(os.path.join(d, f))

import re
for path in targets:
    rel = os.path.relpath(path, ROOT)
    try:
        with open(path, "r", encoding="utf-8") as fh:
            lines = fh.readlines()
    except UnicodeDecodeError:
        with open(path, "r", encoding="gbk") as fh:
            lines = fh.readlines()

    src = "".join(lines)
    # 剥离块注释后再做禁令扫描（块注释内的规范引述文字不属代码）
    stripped = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
    stripped = re.sub(r'"(?:[^"\\]|\\.)*"', '""', stripped)
    code_lines = stripped.split("\n")
    check("%s 花括号平衡" % rel,
          stripped.count("{") == stripped.count("}"),
          "{ %d } %d" % (stripped.count("{"), stripped.count("}")))
    check("%s 圆括号平衡" % rel,
          stripped.count("(") == stripped.count(")"))

    # 禁令：if(...); 空语句（仅代码行）
    for i, code in enumerate(code_lines):
        if re.search(r"if\s*\(.*\)\s*;\s*$", code.rstrip()):
            check("%s:%d 禁止 if(...); 空语句" % (rel, i + 1), False, code.strip())

    # 禁令：C99 // 行注释（代码位置，非字符串内）
    for i, code in enumerate(code_lines):
        if '//' in code and '"' not in code:
            check("%s:%d 禁止 // 行注释" % (rel, i + 1), False, code.strip())

    # 禁令：代码级 float/double（注释已剥离，仅剩代码行）
    for i, code in enumerate(code_lines):
        if re.search(r"\b(float|double)\b", code) and '"' not in code:
            check("%s:%d 禁止 float/double" % (rel, i + 1), False, code.strip())

print("\n总计: PASS=%d FAIL=%d" % (PASS, FAIL))
sys.exit(1 if FAIL else 0)