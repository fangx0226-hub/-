#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""黑匣子日志复盘脚本（P1 主机侧工具，不依赖 Keil/硬件）。

输入：control/blackbox.c 导出的二进制日志（帧格式见 control/blackbox.h）。
检查六类不变量：
  1. 版本头：magic/格式/固件版本/BUILD_ID/参数版本/头部 CRC/计数；
  2. 时间基准：样本 tick 连续（默认最大间隔 1 tick=10ms），统计 gap 次数/最大 gap；
  3. 安全零输出：非 RUNNING 样本 duty==0 且 steer==servo_center；guard_hold 时 duty==0；
  4. 限幅：tgt_l/r、dv_req、duty_l/r、steer_us 均在日志头声明的参数限幅内；
  5. 故障因果：状态/原因码合法；ENC_*_STALE 前有足够高占空比+零增量+另一轮运动证据；
     STALL 前有高输出+低速持续证据；VISION_STALE 前有帧号停更；LINE_LOST 前有足够
     丢线（允许同帧跨 tick 重复）；FAULT 后若日志内再次 RUNNING，必须经 IDLE 且出现
     KEY_RESET 事件；
  6. 编码器一致性：RUNNING 且非 hold 时 meas == enc*100/enc_pulse_per_cm（容差 ±1）。

用法：
  python tools/review_log.py <log.bin> [--max-gap-ticks 1]
  python tools/review_log.py --selftest
退出码：0=PASS；1=发现违规/解析失败；2=用法或读文件错误。
"""

import argparse
import copy
import os
import re
import struct
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
VERSION_HEADER = os.path.join(ROOT, "config", "version.h")

HEADER_SIZE = 96
SAMPLE_SIZE = 36
EVENT_SIZE = 8
LOG_FORMAT_VERSION = 2
SOF0 = 0xAA
SOF1 = 0x55
REC_HEADER = 1
REC_SAMPLE = 2
REC_EVENT = 3

STATE_IDLE = 0
STATE_CONFIG = 1
STATE_RUNNING = 2
STATE_STOPPED = 3
STATE_FAULT = 4

REASON_NONE = 0
REASON_KEY_STOP = 1
REASON_KEY_FAULT = 2
REASON_VISION_STALE = 3
REASON_LINE_LOST = 4
REASON_ENC_L_STALE = 5
REASON_ENC_R_STALE = 6
REASON_STALL = 7
REASON_STARTLINE_DONE = 8
REASON_OUTLET_WDOG = 9
REASON_IMU_NOT_READY = 10

FLAG_VALID = 0x01
FLAG_IMG_STALE = 0x02
FLAG_GUARD_HOLD = 0x04
FLAG_STALL = 0x40
FLAG_LEASE = 0x80

EVT_STATE = 1
EVT_STOP = 2
EVT_KEY = 3
EVT_ELEM = 4
EVT_PARAM = 5
EVT_IMU = 6
EVT_LIMIT = 7
EVT_BOOT = 8
EVT_KEY_RESET = 9

FAULT_REASONS = {REASON_KEY_FAULT, REASON_ENC_L_STALE, REASON_ENC_R_STALE,
                 REASON_STALL, REASON_OUTLET_WDOG, REASON_IMU_NOT_READY}
STOP_REASONS = {REASON_KEY_STOP, REASON_VISION_STALE, REASON_LINE_LOST,
                REASON_STARTLINE_DONE}

CATEGORIES = ("parse", "version", "time", "safety_zero", "limits",
              "fault_causality", "encoder")
CAT_NAMES = {
    "parse": "二进制解析",
    "version": "版本头",
    "time": "时间基准",
    "safety_zero": "安全零输出",
    "limits": "限幅",
    "fault_causality": "故障因果",
    "encoder": "编码器一致性",
}


class ParseError(Exception):
    pass


def crc16_ccitt(data):
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def u16(buf, off):
    return struct.unpack_from("<H", buf, off)[0]


def u32(buf, off):
    return struct.unpack_from("<I", buf, off)[0]


def put_u16(buf, off, val):
    struct.pack_into("<H", buf, off, val & 0xFFFF)


def put_u32(buf, off, val):
    struct.pack_into("<I", buf, off, val & 0xFFFFFFFF)


def load_expected_version():
    with open(VERSION_HEADER, "r", encoding="utf-8") as fh:
        text = fh.read()

    def grab(define):
        m = re.search(r"#define\s+" + define + r"\s+(\d+)", text)
        if not m:
            raise RuntimeError("config/version.h 缺少 " + define)
        return int(m.group(1))

    m = re.search(r'#define\s+BUILD_ID\s+"([^"]*)"', text)
    if not m:
        raise RuntimeError("config/version.h 缺少 BUILD_ID")
    return {
        "major": grab("FW_VERSION_MAJOR"),
        "minor": grab("FW_VERSION_MINOR"),
        "patch": grab("FW_VERSION_PATCH"),
        "build_id": m.group(1),
        "param_version": grab("PARAM_VERSION"),
    }


def parse_header(payload):
    if len(payload) != HEADER_SIZE:
        raise ParseError("HEADER 长度 %d != %d" % (len(payload), HEADER_SIZE))
    h = {
        "magic": bytes(payload[0:4]),
        "format_version": payload[4],
        "header_size": payload[5],
        "test_mode": payload[6],
        "fw_major": payload[8],
        "fw_minor": payload[9],
        "fw_patch": payload[10],
        "build_id": bytes(payload[12:28]).split(b"\0", 1)[0].decode("ascii", "replace"),
        "param_version": u16(payload, 28),
        "param_size": u16(payload, 30),
        "param_crc": u16(payload, 32),
        "ring_n": u16(payload, 34),
        "event_n": u16(payload, 36),
        "sample_size": payload[38],
        "event_size": payload[39],
        "tick_ms": u16(payload, 40),
        "enc_pulse_per_cm": u16(payload, 42),
        "outlet_vmax_cm_s": u16(payload, 44),
        "diff_dv_max": u16(payload, 46),
        "wheel_out_max": u16(payload, 48),
        "servo_center_us": u16(payload, 50),
        "servo_min_us": u16(payload, 52),
        "servo_max_us": u16(payload, 54),
        "stall_out_thr": u16(payload, 56),
        "stall_spd_thr": u16(payload, 58),
        "enc_stale_confirm_tick": u16(payload, 60),
        "line_hold_tick": u16(payload, 62),
        "lost_stop_tick": u16(payload, 64),
        "stale_max_tick": u16(payload, 66),
        "sample_count": u16(payload, 68),
        "event_count": u16(payload, 70),
        "frozen_tick": u32(payload, 72),
        "outlet_lease_tick": u16(payload, 76),
        "line_recover_frames": u16(payload, 78),
        "spd_min_cm_s": u16(payload, 80),
        "spd_accel_step": u16(payload, 82),
        "stall_tick_confirm": u16(payload, 84),
        "stall_enable_tick": u16(payload, 86),
        "header_crc": u16(payload, 94),
        "header_crc_ok": crc16_ccitt(payload[:94]) == u16(payload, 94),
    }
    return h


SAMPLE_KEYS = (
    "tick", "frame_id",
    "enc_l", "enc_r", "meas_l", "meas_r",
    "base_req", "dv_req", "tgt_l", "tgt_r",
    "duty_l", "duty_r", "steer_us", "steer_err",
    "state", "stop_reason", "elem", "flags",
)


def parse_sample(payload):
    if len(payload) != SAMPLE_SIZE:
        raise ParseError("SAMPLE 长度 %d != %d" % (len(payload), SAMPLE_SIZE))
    vals = struct.unpack("<II12h4B", payload)
    return dict(zip(SAMPLE_KEYS, vals))


def parse_event(payload):
    if len(payload) != EVENT_SIZE:
        raise ParseError("EVENT 长度 %d != %d" % (len(payload), EVENT_SIZE))
    tick, code, arg0, arg1 = struct.unpack("<IBBH", payload)
    return {"tick": tick, "code": code, "arg0": arg0, "arg1": arg1}


def parse_log(data):
    pos = 0
    header = None
    events = []
    samples = []
    first_type = None
    while pos < len(data):
        if len(data) - pos < 6:
            raise ParseError("偏移 %d 处帧头不完整（截断）" % pos)
        if data[pos] != SOF0 or data[pos + 1] != SOF1:
            raise ParseError("偏移 %d 处帧同步字错误: %02X %02X"
                             % (pos, data[pos], data[pos + 1]))
        rtype = data[pos + 2]
        length = data[pos + 3]
        need = 6 + length
        if len(data) - pos < need:
            raise ParseError("偏移 %d 处帧负载截断（需 %d 字节）" % (pos, need))
        if first_type is None:
            first_type = rtype
        payload = data[pos + 4:pos + 4 + length]
        got_crc = u16(data, pos + 4 + length)
        calc_crc = crc16_ccitt(data[pos + 2:pos + 4 + length])
        if got_crc != calc_crc:
            raise ParseError("偏移 %d 处记录 CRC 不匹配: got=%04X calc=%04X"
                             % (pos, got_crc, calc_crc))
        if rtype == REC_HEADER:
            if header is not None:
                raise ParseError("出现重复 HEADER 记录")
            header = parse_header(payload)
        elif rtype == REC_SAMPLE:
            samples.append(parse_sample(payload))
        elif rtype == REC_EVENT:
            events.append(parse_event(payload))
        else:
            raise ParseError("偏移 %d 处未知记录类型 %d" % (pos, rtype))
        pos += need
    if header is None:
        raise ParseError("缺少 HEADER 记录")
    if first_type != REC_HEADER:
        raise ParseError("首记录不是 HEADER（type=%s）" % first_type)
    return header, events, samples


def add_v(v, cat, msg):
    if len(v[cat]) < 12:
        v[cat].append(msg)
    elif len(v[cat]) == 12:
        v[cat].append("...(同类违规过多，后续省略)")


def check_version(h, expected, nevents, nsamples, v):
    cat = "version"
    if h["magic"] != b"SCBB":
        add_v(v, cat, "magic=%r 应为 b'SCBB'" % h["magic"])
    if h["format_version"] != LOG_FORMAT_VERSION:
        add_v(v, cat, "format_version=%d 应为 %d"
              % (h["format_version"], LOG_FORMAT_VERSION))
    if h["header_size"] != HEADER_SIZE:
        add_v(v, cat, "header_size=%d 应为 %d" % (h["header_size"], HEADER_SIZE))
    if not h["header_crc_ok"]:
        add_v(v, cat, "header_crc16 校验失败")
    if h["sample_size"] != SAMPLE_SIZE:
        add_v(v, cat, "sample_size=%d 应为 %d" % (h["sample_size"], SAMPLE_SIZE))
    if h["event_size"] != EVENT_SIZE:
        add_v(v, cat, "event_size=%d 应为 %d" % (h["event_size"], EVENT_SIZE))
    if h["test_mode"] < 1 or h["test_mode"] > 7:
        add_v(v, cat, "test_mode=%d 超出 1..7" % h["test_mode"])
    exp_fw = (expected["major"], expected["minor"], expected["patch"])
    got_fw = (h["fw_major"], h["fw_minor"], h["fw_patch"])
    if got_fw != exp_fw:
        add_v(v, cat, "固件版本 %d.%d.%d != 期望 %d.%d.%d"
              % (got_fw + exp_fw))
    if h["build_id"] != expected["build_id"]:
        add_v(v, cat, "BUILD_ID=%r != 期望 %r"
              % (h["build_id"], expected["build_id"]))
    if h["param_version"] != expected["param_version"]:
        add_v(v, cat, "PARAM_VERSION=%d != 期望 %d"
              % (h["param_version"], expected["param_version"]))
    if h["param_size"] == 0 or h["param_size"] > 512:
        add_v(v, cat, "param_size=%d 超出 (0,512]" % h["param_size"])
    if h["ring_n"] not in (128, 256):
        add_v(v, cat, "ring_n=%d 仅支持 128/256" % h["ring_n"])
    if h["event_n"] not in (16, 32, 64):
        add_v(v, cat, "event_n=%d 仅支持 16/32/64" % h["event_n"])
    if h["tick_ms"] != 10:
        add_v(v, cat, "tick_ms=%d 应为 10" % h["tick_ms"])
    if h["sample_count"] != nsamples:
        add_v(v, cat, "头 sample_count=%d 与实际 %d 不符"
              % (h["sample_count"], nsamples))
    if h["event_count"] != nevents:
        add_v(v, cat, "头 event_count=%d 与实际 %d 不符"
              % (h["event_count"], nevents))
    if h["sample_count"] > h["ring_n"]:
        add_v(v, cat, "sample_count=%d > ring_n=%d"
              % (h["sample_count"], h["ring_n"]))
    if h["event_count"] > h["event_n"]:
        add_v(v, cat, "event_count=%d > event_n=%d"
              % (h["event_count"], h["event_n"]))
    if h["servo_min_us"] > h["servo_center_us"] or \
            h["servo_center_us"] > h["servo_max_us"]:
        add_v(v, cat, "舵机限位参数非法: min=%d center=%d max=%d"
              % (h["servo_min_us"], h["servo_center_us"], h["servo_max_us"]))
    if h["enc_pulse_per_cm"] == 0:
        add_v(v, cat, "enc_pulse_per_cm=0")
    if h["stall_out_thr"] == 0:
        add_v(v, cat, "stall_out_thr=0")
    if h["stall_tick_confirm"] == 0:
        add_v(v, cat, "stall_tick_confirm=0")
    if h["enc_stale_confirm_tick"] == 0:
        add_v(v, cat, "enc_stale_confirm_tick=0")


def check_time(samples, opts, v, stats):
    cat = "time"
    n = len(samples)
    stats["samples"] = n
    if n == 0:
        add_v(v, cat, "日志无样本记录")
        stats["max_gap_ticks"] = 0
        stats["gap_count"] = 0
        return
    max_gap = 0
    gaps = 0
    max_allowed = int(opts.get("max_gap_ticks", 1))
    for i in range(1, n):
        prev = samples[i - 1]["tick"]
        cur = samples[i]["tick"]
        diff = (cur - prev) & 0xFFFFFFFF
        if diff == 0:
            add_v(v, cat, "样本#%d tick=%d 与上一条重复" % (i, cur))
            continue
        if diff > 0x80000000:
            add_v(v, cat, "样本#%d tick 回退: %d -> %d" % (i, prev, cur))
            continue
        if diff > max_gap:
            max_gap = diff
        if diff > max_allowed:
            gaps += 1
            if gaps <= 8:
                add_v(v, cat, "样本#%d 时间间隙 %d tick（%d -> %d，上限 %d）"
                      % (i, diff, prev, cur, max_allowed))
    stats["max_gap_ticks"] = max_gap
    stats["gap_count"] = gaps


NON_POWERED_MODES = {1, 2, 3, 4}  # CAMERA/OBSERVE/ENCODER/SERVO
SERVO_TEST_MODE = 4


def check_safety_zero(samples, h, v):
    cat = "safety_zero"
    center = h["servo_center_us"]
    mode = h["test_mode"]
    non_powered = mode in NON_POWERED_MODES
    for i, s in enumerate(samples):
        if non_powered and (s["duty_l"] != 0 or s["duty_r"] != 0):
            add_v(v, cat, "样本#%d tick=%d 非动力 test_mode=%d 但 duty=(%d,%d)≠0"
                  % (i, s["tick"], mode, s["duty_l"], s["duty_r"]))
        if s["state"] != STATE_RUNNING:
            if s["duty_l"] != 0 or s["duty_r"] != 0:
                add_v(v, cat, "样本#%d tick=%d state=%d 非运行但 duty=(%d,%d)≠0"
                      % (i, s["tick"], s["state"], s["duty_l"], s["duty_r"]))
            if mode != SERVO_TEST_MODE and s["steer_us"] != center:
                add_v(v, cat, "样本#%d tick=%d state=%d 非运行但 steer_us=%d != center=%d"
                      % (i, s["tick"], s["state"], s["steer_us"], center))
        elif (s["flags"] & FLAG_GUARD_HOLD) != 0:
            if s["duty_l"] != 0 or s["duty_r"] != 0:
                add_v(v, cat, "样本#%d tick=%d guard_hold 但 duty=(%d,%d)≠0"
                      % (i, s["tick"], s["duty_l"], s["duty_r"]))


def check_limits(samples, h, v):
    cat = "limits"
    vmax = h["outlet_vmax_cm_s"]
    dvmax = h["diff_dv_max"]
    dmax = h["wheel_out_max"]
    smin = h["servo_min_us"]
    smax = h["servo_max_us"]
    for i, s in enumerate(samples):
        if abs(s["tgt_l"]) > vmax or abs(s["tgt_r"]) > vmax:
            add_v(v, cat, "样本#%d tick=%d tgt=(%d,%d) 超出 ±%d"
                  % (i, s["tick"], s["tgt_l"], s["tgt_r"], vmax))
        if abs(s["dv_req"]) > dvmax:
            add_v(v, cat, "样本#%d tick=%d dv_req=%d 超出 ±%d"
                  % (i, s["tick"], s["dv_req"], dvmax))
        if abs(s["duty_l"]) > dmax or abs(s["duty_r"]) > dmax:
            add_v(v, cat, "样本#%d tick=%d duty=(%d,%d) 超出 ±%d"
                  % (i, s["tick"], s["duty_l"], s["duty_r"], dmax))
        if s["steer_us"] < smin or s["steer_us"] > smax:
            add_v(v, cat, "样本#%d tick=%d steer_us=%d 超出 [%d,%d]"
                  % (i, s["tick"], s["steer_us"], smin, smax))


def trunc_div(a, b):
    if b == 0:
        b = 1
    if a >= 0:
        return a // b
    return -((-a) // b)


def clamp_i16(val):
    if val > 32767:
        return 32767
    if val < -32767:
        return -32767
    return val


def check_encoder(samples, h, v):
    cat = "encoder"
    ppc = h["enc_pulse_per_cm"]
    if ppc == 0:
        ppc = 1
    for i, s in enumerate(samples):
        if s["state"] != STATE_RUNNING:
            continue
        if (s["flags"] & FLAG_GUARD_HOLD) != 0:
            continue
        exp_l = clamp_i16(trunc_div(s["enc_l"] * 100, ppc))
        exp_r = clamp_i16(trunc_div(s["enc_r"] * 100, ppc))
        if abs(s["meas_l"] - exp_l) > 1:
            add_v(v, cat, "样本#%d tick=%d meas_l=%d != enc_l=%d 换算值 %d(±1)"
                  % (i, s["tick"], s["meas_l"], s["enc_l"], exp_l))
        if abs(s["meas_r"] - exp_r) > 1:
            add_v(v, cat, "样本#%d tick=%d meas_r=%d != enc_r=%d 换算值 %d(±1)"
                  % (i, s["tick"], s["meas_r"], s["enc_r"], exp_r))


def is_valid_line(sample):
    return (sample["flags"] & FLAG_VALID) != 0 and \
           (sample["flags"] & FLAG_IMG_STALE) == 0


def tick_in_window(t, start, end):
    """32 位无符号 tick 区间判断（start..end 跨度 < 2^31）。"""
    span = (end - start) & 0xFFFFFFFF
    if span >= 0x80000000:
        return False
    return ((t - start) & 0xFFFFFFFF) <= span


def current_run_start_tick(samples, fault_idx):
    """返回当前连续 RUNNING 段的起始 tick；日志从 RUNNING 中途开始时返回 None。"""
    j = fault_idx - 1
    while j >= 0 and samples[j]["state"] == STATE_RUNNING:
        j -= 1
    if j < 0:
        return None
    if j + 1 < len(samples):
        return samples[j + 1]["tick"]
    return None


def check_fault_causality(header, events, samples, v):
    cat = "fault_causality"
    for e in events:
        if e["code"] < 1 or e["code"] > 9:
            add_v(v, cat, "事件 tick=%d code=%d 非法" % (e["tick"], e["code"]))

    for i, s in enumerate(samples):
        if s["state"] < 0 or s["state"] > 4:
            add_v(v, cat, "样本#%d state=%d 非法" % (i, s["state"]))
        if s["stop_reason"] < 0 or s["stop_reason"] > 10:
            add_v(v, cat, "样本#%d stop_reason=%d 非法" % (i, s["stop_reason"]))
        if s["elem"] < 0 or s["elem"] > 6:
            add_v(v, cat, "样本#%d elem=%d 非法" % (i, s["elem"]))
        if s["state"] == STATE_RUNNING and s["stop_reason"] != REASON_NONE:
            add_v(v, cat, "样本#%d RUNNING 但 stop_reason=%d"
                  % (i, s["stop_reason"]))
        if s["state"] == STATE_FAULT:
            if s["stop_reason"] == REASON_NONE:
                add_v(v, cat, "样本#%d FAULT 但 stop_reason=0" % i)
            elif s["stop_reason"] not in FAULT_REASONS:
                add_v(v, cat, "样本#%d FAULT 原因码 %d 非故障类"
                      % (i, s["stop_reason"]))
        if s["state"] == STATE_STOPPED:
            if s["stop_reason"] == REASON_NONE:
                add_v(v, cat, "样本#%d STOPPED 但 stop_reason=0" % i)
            elif s["stop_reason"] not in STOP_REASONS:
                add_v(v, cat, "样本#%d STOPPED 原因码 %d 非停车类"
                      % (i, s["stop_reason"]))

    out_thr = header["stall_out_thr"]
    spd_thr = header["stall_spd_thr"]
    enable_tick = header["stall_enable_tick"]

    # 编码器停更因果：确认窗内高 duty + 本轴 enc=0 + 另一轮运动
    confirm = header["enc_stale_confirm_tick"]
    if confirm <= 0:
        confirm = 1
    for i, s in enumerate(samples):
        reason = s["stop_reason"]
        if reason not in (REASON_ENC_L_STALE, REASON_ENC_R_STALE):
            continue
        if i > 0 and samples[i - 1]["stop_reason"] == reason:
            continue
        if i < confirm:
            add_v(v, cat, "样本#%d tick=%d %s 缺少足够前置证据(%d<%d)"
                  % (i, s["tick"], "ENC_L_STALE" if reason == REASON_ENC_L_STALE
                     else "ENC_R_STALE", i, confirm))
            continue
        run_start = current_run_start_tick(samples, i)
        window_start = samples[i - confirm]["tick"]
        if run_start is not None and \
                ((window_start - run_start) & 0xFFFFFFFF) < enable_tick:
            add_v(v, cat, "样本#%d tick=%d %s 证据窗起点 tick=%d 早于 run_start+stall_enable_tick=%d"
                  % (i, s["tick"],
                     "ENC_L_STALE" if reason == REASON_ENC_L_STALE else "ENC_R_STALE",
                     window_start, ((run_start + enable_tick) & 0xFFFFFFFF)))
        window = samples[i - confirm:i]
        ok = True
        for j, w in enumerate(window):
            if w["state"] != STATE_RUNNING:
                ok = False
                break
            if reason == REASON_ENC_L_STALE:
                cond = (abs(w["duty_l"]) > out_thr and w["enc_l"] == 0
                        and abs(w["meas_r"]) > spd_thr)
            else:
                cond = (abs(w["duty_r"]) > out_thr and w["enc_r"] == 0
                        and abs(w["meas_l"]) > spd_thr)
            if not cond:
                ok = False
                break
        if not ok:
            add_v(v, cat, "样本#%d tick=%d %s 前置 %d tick 证据不足"
                  % (i, s["tick"], "ENC_L_STALE" if reason == REASON_ENC_L_STALE
                     else "ENC_R_STALE", confirm))

    # 堵转因果：确认窗内高输出 + 本轴低速，且不早于 stall_enable_tick；样本带 STALL 标志
    stall_confirm = header["stall_tick_confirm"]
    if stall_confirm <= 0:
        stall_confirm = 1
    for i, s in enumerate(samples):
        if s["stop_reason"] != REASON_STALL:
            continue
        if i > 0 and samples[i - 1]["stop_reason"] == REASON_STALL:
            continue
        if i < stall_confirm:
            add_v(v, cat, "样本#%d tick=%d STALL 缺少前置证据(%d<%d)"
                  % (i, s["tick"], i, stall_confirm))
            continue
        run_start = current_run_start_tick(samples, i)
        window_start = samples[i - stall_confirm]["tick"]
        if run_start is not None and \
                ((window_start - run_start) & 0xFFFFFFFF) < enable_tick:
            add_v(v, cat, "样本#%d tick=%d STALL 证据窗起点 tick=%d 早于 run_start+stall_enable_tick=%d"
                  % (i, s["tick"], window_start,
                     ((run_start + enable_tick) & 0xFFFFFFFF)))
        window = samples[i - stall_confirm:i]
        ok = True
        for w in window:
            if w["state"] != STATE_RUNNING:
                ok = False
                break
            cond_l = abs(w["duty_l"]) > out_thr and abs(w["meas_l"]) < spd_thr
            cond_r = abs(w["duty_r"]) > out_thr and abs(w["meas_r"]) < spd_thr
            if not (cond_l or cond_r):
                ok = False
                break
        if not ok:
            add_v(v, cat, "样本#%d tick=%d STALL 前置 %d tick 高输出+低速证据不足"
                  % (i, s["tick"], stall_confirm))
        if (s["flags"] & FLAG_STALL) == 0:
            add_v(v, cat, "样本#%d tick=%d STALL 但缺少 STALL 标志" % (i, s["tick"]))

    # 图像超时因果：原因粘滞（断流后新帧恢复但中线仍丢线会保留 VISION_STALE），
    # 因此检查本次 RUNNING 段内是否曾出现 frame_id 停更 >= stale_max_tick 或 IMG_STALE
    stale_max = header["stale_max_tick"]
    if stale_max <= 0:
        stale_max = 1
    for i, s in enumerate(samples):
        if s["stop_reason"] != REASON_VISION_STALE:
            continue
        if i > 0 and samples[i - 1]["stop_reason"] == REASON_VISION_STALE:
            continue
        seg_start = i
        while seg_start > 0 and samples[seg_start - 1]["state"] == STATE_RUNNING:
            seg_start -= 1
        found = False
        for w in samples[seg_start:i]:
            if (w["flags"] & FLAG_IMG_STALE) != 0:
                found = True
                break
        if not found:
            j = seg_start
            while j <= i:
                k = j
                while k + 1 <= i and samples[k + 1]["frame_id"] == samples[j]["frame_id"]:
                    k += 1
                span = (samples[k]["tick"] - samples[j]["tick"]) & 0xFFFFFFFF
                if span >= stale_max:
                    found = True
                    break
                j = k + 1
        if not found:
            add_v(v, cat, "样本#%d tick=%d VISION_STALE 本次 RUNNING 段无帧停更>=%d tick 证据"
                  % (i, s["tick"], stale_max))

    # 丢线停车因果：lost_stop_tick 前窗口内有效线样本必须同属最后有效帧
    # （10ms 采样 vs 13-15ms 帧周期，同一帧可重复出现在 2 个样本中）
    lost = header["lost_stop_tick"]
    if lost <= 0:
        lost = 1
    for i, s in enumerate(samples):
        if s["stop_reason"] != REASON_LINE_LOST:
            continue
        if i > 0 and samples[i - 1]["stop_reason"] == REASON_LINE_LOST:
            continue
        if is_valid_line(s):
            add_v(v, cat, "样本#%d tick=%d LINE_LOST 当拍仍标记有效中线" % (i, s["tick"]))
        if i < lost:
            add_v(v, cat, "样本#%d tick=%d LINE_LOST 缺少足够前置丢线历史(%d<%d)"
                  % (i, s["tick"], i, lost))
            continue
        window = samples[i - lost:i]
        valid_pos = [j for j, w in enumerate(window) if is_valid_line(w)]
        if valid_pos:
            prefix = list(range(0, len(valid_pos)))
            fids = {window[j]["frame_id"] for j in valid_pos}
            if valid_pos != prefix:
                add_v(v, cat, "样本#%d tick=%d LINE_LOST 前窗口有效线样本非前缀连续"
                      % (i, s["tick"]))
            elif len(fids) != 1:
                add_v(v, cat, "样本#%d tick=%d LINE_LOST 前窗口含多个有效帧 %s"
                      % (i, s["tick"], sorted(fids)))

    # 出口看门狗因果：触发当拍应带 lease 标志
    for i, s in enumerate(samples):
        if s["stop_reason"] != REASON_OUTLET_WDOG:
            continue
        if i > 0 and samples[i - 1]["stop_reason"] == REASON_OUTLET_WDOG:
            continue
        if (s["flags"] & FLAG_LEASE) == 0:
            add_v(v, cat, "样本#%d tick=%d OUTLET_WDOG 但无 lease 标志" % (i, s["tick"]))

    # KEY_STOP / STARTLINE_DONE 来源检查（连续同原因样本只检查首拍）
    for i, s in enumerate(samples):
        reason = s["stop_reason"]
        if i > 0 and samples[i - 1]["state"] == s["state"] and \
                samples[i - 1]["stop_reason"] == reason:
            continue
        if reason == REASON_KEY_STOP:
            if i == 0 or samples[i - 1]["state"] != STATE_RUNNING:
                add_v(v, cat, "样本#%d tick=%d KEY_STOP 前一拍非 RUNNING" % (i, s["tick"]))
        if reason == REASON_STARTLINE_DONE:
            if i == 0 or samples[i - 1]["state"] != STATE_RUNNING:
                add_v(v, cat, "样本#%d tick=%d STARTLINE_DONE 前一拍非 RUNNING"
                      % (i, s["tick"]))
            if not any(w["elem"] == 6 for w in samples[:i]):
                add_v(v, cat, "样本#%d tick=%d STARTLINE_DONE 无起跑线元素证据"
                      % (i, s["tick"]))

    # FAULT 后若再次 RUNNING：必须先经 IDLE 且区间内出现 KEY_RESET 事件
    in_fault = False
    saw_idle = False
    last_fault_tick = 0
    for i, s in enumerate(samples):
        st = s["state"]
        if st == STATE_FAULT:
            in_fault = True
            saw_idle = False
            last_fault_tick = s["tick"]
            continue
        if not in_fault:
            continue
        if st == STATE_IDLE:
            saw_idle = True
            continue
        if st == STATE_RUNNING:
            if not saw_idle:
                add_v(v, cat, "样本#%d tick=%d FAULT 后未先回 IDLE 而进入 RUNNING"
                      % (i, s["tick"]))
            else:
                found = False
                for e in events:
                    if e["code"] == EVT_KEY_RESET and \
                            tick_in_window(e["tick"], last_fault_tick, s["tick"]):
                        found = True
                        break
                if not found:
                    add_v(v, cat, "样本#%d tick=%d FAULT 后再次 RUNNING 缺少 KEY_RESET 事件"
                          % (i, s["tick"]))
            in_fault = False
            saw_idle = False
        elif st in (STATE_STOPPED, STATE_CONFIG):
            add_v(v, cat, "样本#%d tick=%d FAULT 后未先回 IDLE 而进入 state=%d"
                  % (i, s["tick"], st))
            in_fault = False
            saw_idle = False


def review_bytes(data, opts=None, expected=None):
    if opts is None:
        opts = {"max_gap_ticks": 1}
    if expected is None:
        expected = load_expected_version()
    v = {cat: [] for cat in CATEGORIES}
    stats = {}
    try:
        header, events, samples = parse_log(data)
    except ParseError as exc:
        v["parse"].append(str(exc))
        return {
            "ok": False,
            "violations": v,
            "stats": stats,
            "exit_code": 1,
            "header": None,
            "events": [],
            "samples": [],
        }

    check_version(header, expected, len(events), len(samples), v)
    if samples and header["frozen_tick"] != samples[-1]["tick"]:
        add_v(v, "version", "frozen_tick=%d != 末样本 tick=%d"
              % (header["frozen_tick"], samples[-1]["tick"]))
    check_time(samples, opts, v, stats)
    check_safety_zero(samples, header, v)
    check_limits(samples, header, v)
    check_encoder(samples, header, v)
    check_fault_causality(header, events, samples, v)

    bad = sum(len(v[c]) for c in CATEGORIES)
    return {
        "ok": bad == 0,
        "violations": v,
        "stats": stats,
        "exit_code": 0 if bad == 0 else 1,
        "header": header,
        "events": events,
        "samples": samples,
    }


def print_report(result):
    v = result["violations"]
    stats = result.get("stats", {})
    for cat in CATEGORIES:
        msgs = v.get(cat, [])
        status = "PASS" if not msgs else "FAIL"
        print("[%s] %s" % (status, CAT_NAMES[cat]))
        for msg in msgs:
            print("  - " + msg)
    if stats:
        print("[统计] 样本=%d 事件=%d 最大tick间隔=%s gap次数=%s"
              % (stats.get("samples", 0),
                 len(result.get("events", [])),
                 stats.get("max_gap_ticks", "-"),
                 stats.get("gap_count", "-")))
    print("结果: %s" % ("PASS" if result["ok"] else "FAIL (NOT VERIFIED)"))


# =====================================================================
# 合成日志构建与自测（--selftest）
# =====================================================================
def pack_frame(rtype, payload):
    body = bytes([rtype, len(payload)]) + payload
    crc = crc16_ccitt(body)
    return bytes([SOF0, SOF1]) + body + struct.pack("<H", crc)


def build_header_payload(cfg, magic=b"SCBB", bad_header_crc=False):
    p = bytearray(HEADER_SIZE)
    p[0:4] = magic
    p[4] = LOG_FORMAT_VERSION
    p[5] = HEADER_SIZE
    p[6] = cfg["test_mode"]
    p[7] = 0
    p[8] = cfg["fw_major"]
    p[9] = cfg["fw_minor"]
    p[10] = cfg["fw_patch"]
    p[11] = 0
    bid = cfg["build_id"].encode("ascii")[:16]
    p[12:12 + len(bid)] = bid
    put_u16(p, 28, cfg["param_version"])
    put_u16(p, 30, cfg["param_size"])
    put_u16(p, 32, cfg["param_crc"])
    put_u16(p, 34, cfg["ring_n"])
    put_u16(p, 36, cfg["event_n"])
    p[38] = SAMPLE_SIZE
    p[39] = EVENT_SIZE
    put_u16(p, 40, cfg["tick_ms"])
    put_u16(p, 42, cfg["enc_pulse_per_cm"])
    put_u16(p, 44, cfg["outlet_vmax_cm_s"])
    put_u16(p, 46, cfg["diff_dv_max"])
    put_u16(p, 48, cfg["wheel_out_max"])
    put_u16(p, 50, cfg["servo_center_us"])
    put_u16(p, 52, cfg["servo_min_us"])
    put_u16(p, 54, cfg["servo_max_us"])
    put_u16(p, 56, cfg["stall_out_thr"])
    put_u16(p, 58, cfg["stall_spd_thr"])
    put_u16(p, 60, cfg["enc_stale_confirm_tick"])
    put_u16(p, 62, cfg["line_hold_tick"])
    put_u16(p, 64, cfg["lost_stop_tick"])
    put_u16(p, 66, cfg["stale_max_tick"])
    put_u16(p, 68, cfg["sample_count"])
    put_u16(p, 70, cfg["event_count"])
    put_u32(p, 72, cfg["frozen_tick"])
    put_u16(p, 76, cfg["outlet_lease_tick"])
    put_u16(p, 78, cfg["line_recover_frames"])
    put_u16(p, 80, cfg["spd_min_cm_s"])
    put_u16(p, 82, cfg["spd_accel_step"])
    put_u16(p, 84, cfg["stall_tick_confirm"])
    put_u16(p, 86, cfg["stall_enable_tick"])
    crc = crc16_ccitt(p[:94])
    if bad_header_crc:
        crc ^= 0xFFFF
    put_u16(p, 94, crc)
    return bytes(p)


def pack_sample(s):
    return struct.pack(
        "<II12h4B",
        s["tick"] & 0xFFFFFFFF, s["frame_id"] & 0xFFFFFFFF,
        s["enc_l"], s["enc_r"], s["meas_l"], s["meas_r"],
        s["base_req"], s["dv_req"], s["tgt_l"], s["tgt_r"],
        s["duty_l"], s["duty_r"], s["steer_us"], s["steer_err"],
        s["state"], s["stop_reason"], s["elem"], s["flags"])


def pack_event(e):
    return struct.pack("<IBBH", e["tick"] & 0xFFFFFFFF, e["code"],
                       e["arg0"], e["arg1"])


def build_log(cfg, events, samples, magic=b"SCBB", bad_header_crc=False):
    out = bytearray()
    out += pack_frame(REC_HEADER,
                      build_header_payload(cfg, magic, bad_header_crc))
    for e in events:
        out += pack_frame(REC_EVENT, pack_event(e))
    for s in samples:
        out += pack_frame(REC_SAMPLE, pack_sample(s))
    return bytes(out)


def make_sample(tick, state, reason=REASON_NONE, **kw):
    s = {
        "tick": tick,
        "frame_id": 10 + (tick & 0xFF),
        "enc_l": 0,
        "enc_r": 0,
        "meas_l": 0,
        "meas_r": 0,
        "base_req": 0,
        "dv_req": 0,
        "tgt_l": 0,
        "tgt_r": 0,
        "duty_l": 0,
        "duty_r": 0,
        "steer_us": 1500,
        "steer_err": 0,
        "state": state,
        "stop_reason": reason,
        "elem": 0,
        "flags": FLAG_VALID,
    }
    s.update(kw)
    return s


def make_valid_case(expected):
    cfg = {
        "test_mode": 7,
        "fw_major": expected["major"],
        "fw_minor": expected["minor"],
        "fw_patch": expected["patch"],
        "build_id": expected["build_id"],
        "param_version": expected["param_version"],
        "param_size": 420,
        "param_crc": 0,
        "ring_n": 256,
        "event_n": 32,
        "tick_ms": 10,
        "enc_pulse_per_cm": 100,
        "outlet_vmax_cm_s": 600,
        "diff_dv_max": 60,
        "wheel_out_max": 7500,
        "servo_center_us": 1500,
        "servo_min_us": 1000,
        "servo_max_us": 2000,
        "stall_out_thr": 4000,
        "stall_spd_thr": 10,
        "enc_stale_confirm_tick": 20,
        "line_hold_tick": 5,
        "lost_stop_tick": 100,
        "stale_max_tick": 3,
        "sample_count": 0,
        "event_count": 0,
        "frozen_tick": 0,
        "outlet_lease_tick": 10,
        "line_recover_frames": 3,
        "spd_min_cm_s": 120,
        "spd_accel_step": 30,
        "stall_tick_confirm": 100,
        "stall_enable_tick": 50,
    }
    samples = []
    tick = 100
    samples.append(make_sample(tick, STATE_IDLE))
    tick += 1
    # 50 拍正常巡线：证据窗起点恰在 run_start + stall_enable_tick(50)
    for _ in range(50):
        samples.append(make_sample(
            tick, STATE_RUNNING, enc_l=100, enc_r=100,
            meas_l=100, meas_r=100, base_req=100,
            tgt_l=100, tgt_r=100, duty_l=1000, duty_r=1000))
        tick += 1
    # 20 拍编码器停更证据窗：左轮高 duty + enc_l=0，右轮运动
    for _ in range(20):
        samples.append(make_sample(
            tick, STATE_RUNNING, enc_l=0, enc_r=100,
            meas_l=0, meas_r=100, base_req=100,
            tgt_l=100, tgt_r=100, duty_l=5000, duty_r=1000))
        tick += 1
    samples.append(make_sample(
        tick, STATE_FAULT, REASON_ENC_L_STALE, enc_l=0, enc_r=100,
        meas_l=0, meas_r=0, steer_us=1500))
    fault_tick = tick
    tick += 1
    reset_tick = tick
    samples.append(make_sample(tick, STATE_IDLE))
    tick += 1
    for _ in range(5):
        samples.append(make_sample(
            tick, STATE_RUNNING, enc_l=100, enc_r=100,
            meas_l=100, meas_r=100, base_req=100,
            tgt_l=100, tgt_r=100, duty_l=1000, duty_r=1000))
        tick += 1
    samples.append(make_sample(tick, STATE_STOPPED, REASON_KEY_STOP))
    last_tick = tick
    events = [{"tick": reset_tick, "code": EVT_KEY_RESET, "arg0": 0, "arg1": 0}]
    cfg["sample_count"] = len(samples)
    cfg["event_count"] = len(events)
    cfg["frozen_tick"] = last_tick
    return cfg, events, samples, fault_tick, reset_tick


def make_line_lost_case(expected):
    """LINE_LOST 正例：同一有效帧在 2 个 10ms 样本重复出现（帧周期 13-15ms）。"""
    cfg, events, samples, _, _ = make_valid_case(expected)
    cfg = copy.deepcopy(cfg)
    cfg["sample_count"] = 111
    cfg["event_count"] = 0
    cfg["frozen_tick"] = 110
    samples = []
    for tick in range(0, 111):
        if tick == 0:
            samples.append(make_sample(tick, STATE_IDLE))
        elif tick < 110:
            flags = 0
            fid = 70
            if tick == 10 or tick == 11:
                flags = FLAG_VALID
                fid = 77
            elif tick > 11:
                fid = 78
            samples.append(make_sample(
                tick, STATE_RUNNING, frame_id=fid, flags=flags,
                enc_l=0, enc_r=0, meas_l=0, meas_r=0,
                duty_l=0, duty_r=0, steer_us=1500))
        else:
            samples.append(make_sample(
                tick, STATE_STOPPED, REASON_LINE_LOST, frame_id=78,
                flags=0, steer_us=1500))
    return cfg, [], samples


def run_selftest():
    expected = load_expected_version()
    cfg, events, samples, fault_tick, reset_tick = make_valid_case(expected)
    base = build_log(cfg, events, samples)
    high_idx = [i for i, s in enumerate(samples) if s["duty_l"] == 5000]
    fault_idx = next(i for i, s in enumerate(samples) if s["state"] == STATE_FAULT)
    normal_idx = next(i for i, s in enumerate(samples)
                      if s["state"] == STATE_RUNNING and s["duty_l"] == 1000
                      and s["enc_l"] == 100)
    stop_idx = len(samples) - 1
    passed = 0
    failed = 0

    def run_case(name, data, expect_ok, expect_cat=None):
        nonlocal passed, failed
        res = review_bytes(data, expected=expected)
        ok = (res["ok"] == expect_ok)
        if not expect_ok and expect_cat is not None:
            ok = ok and len(res["violations"].get(expect_cat, [])) > 0
        if ok:
            passed += 1
            print("[PASS] selftest: %s" % name)
        else:
            failed += 1
            print("[FAIL] selftest: %s (ok=%s expect=%s cat=%s)"
                  % (name, res["ok"], expect_ok, expect_cat))
            for cat in CATEGORIES:
                if res["violations"].get(cat):
                    print("    %s: %s" % (cat, res["violations"][cat][:2]))

    # 正例
    run_case("合法日志（含编码器故障+KEY_RESET+恢复运行）", base, True)

    ll_cfg, ll_events, ll_samples = make_line_lost_case(expected)
    run_case("合法日志：LINE_LOST 窗口含同帧重复有效样本",
             build_log(ll_cfg, ll_events, ll_samples), True)

    stall_cfg = copy.deepcopy(cfg)
    stall_samples = []
    st_tick = 200
    stall_samples.append(make_sample(st_tick, STATE_IDLE))
    st_tick += 1
    # 150 拍高速低反馈：最后 100 拍证据窗起点=run_start+50 (stall_enable_tick)
    for _ in range(150):
        stall_samples.append(make_sample(
            st_tick, STATE_RUNNING, enc_l=0, enc_r=100,
            meas_l=0, meas_r=100, base_req=100,
            tgt_l=100, tgt_r=100, duty_l=5000, duty_r=1000))
        st_tick += 1
    stall_samples.append(make_sample(
        st_tick, STATE_FAULT, REASON_STALL, enc_l=0, enc_r=100,
        meas_l=0, meas_r=0, flags=FLAG_VALID | FLAG_STALL))
    stall_cfg["sample_count"] = len(stall_samples)
    stall_cfg["event_count"] = 0
    stall_cfg["frozen_tick"] = st_tick
    run_case("合法日志：STALL 高输出+低速连续证据",
             build_log(stall_cfg, [], stall_samples), True)

    # VISION_STALE 粘滞原因正例：断帧恢复后新帧仍停线，停止原因保持 VISION_STALE
    vis_cfg = copy.deepcopy(cfg)
    vis_cfg["sample_count"] = 12
    vis_cfg["event_count"] = 0
    vis_cfg["frozen_tick"] = 11
    vis_samples = [make_sample(0, STATE_IDLE)]
    for t in range(1, 11):
        vf = FLAG_VALID
        if t >= 5:
            vf |= FLAG_IMG_STALE
        vis_samples.append(make_sample(
            t, STATE_RUNNING, frame_id=77, flags=vf,
            enc_l=0, enc_r=0, meas_l=0, meas_r=0))
    vis_samples.append(make_sample(
        11, STATE_STOPPED, REASON_VISION_STALE, frame_id=77,
        flags=FLAG_IMG_STALE))
    run_case("合法日志：VISION_STALE 粘滞但段内曾帧停更",
             build_log(vis_cfg, [], vis_samples), True)

    # 版本头检查
    c = copy.deepcopy(cfg)
    c["build_id"] = "wrong-build"
    run_case("版本头：BUILD_ID 不匹配", build_log(c, events, samples),
             False, "version")

    c = copy.deepcopy(cfg)
    c["fw_minor"] = (c["fw_minor"] + 1) & 0xFF
    run_case("版本头：固件版本不匹配", build_log(c, events, samples),
             False, "version")

    c = copy.deepcopy(cfg)
    c["param_version"] += 1
    run_case("版本头：PARAM_VERSION 不匹配", build_log(c, events, samples),
             False, "version")

    c = copy.deepcopy(cfg)
    c["sample_count"] = len(samples) - 1
    run_case("版本头：样本计数不符", build_log(c, events, samples),
             False, "version")

    bad_hcrc = build_log(cfg, events, samples, bad_header_crc=True)
    run_case("版本头：HEADER CRC 错误", bad_hcrc, False, "version")

    bad_magic = build_log(cfg, events, samples, magic=b"XXXX")
    run_case("版本头：magic 错误", bad_magic, False, "version")

    # 时间 gap
    s2 = copy.deepcopy(samples)
    e2 = copy.deepcopy(events)
    for s in s2[2:]:
        s["tick"] += 3
    for e in e2:
        if e["tick"] >= samples[2]["tick"]:
            e["tick"] += 3
    c = copy.deepcopy(cfg)
    c["frozen_tick"] += 3
    run_case("时间基准：出现 3 tick gap", build_log(c, e2, s2),
             False, "time")

    # 安全零输出
    s2 = copy.deepcopy(samples)
    s2[-1]["duty_l"] = 50
    run_case("安全零输出：STOPPED 仍输出 duty", build_log(cfg, events, s2),
             False, "safety_zero")

    s2 = copy.deepcopy(samples)
    s2[0]["steer_us"] = 1600
    run_case("安全零输出：IDLE 舵机未回中", build_log(cfg, events, s2),
             False, "safety_zero")

    # 限幅
    s2 = copy.deepcopy(samples)
    s2[normal_idx]["duty_l"] = 7600
    run_case("限幅：duty 超出 wheel_out_max", build_log(cfg, events, s2),
             False, "limits")

    s2 = copy.deepcopy(samples)
    s2[normal_idx]["tgt_r"] = 650
    run_case("限幅：目标速度超出 outlet_vmax", build_log(cfg, events, s2),
             False, "limits")

    s2 = copy.deepcopy(samples)
    s2[normal_idx]["steer_us"] = 900
    run_case("限幅：舵机脉宽越界", build_log(cfg, events, s2),
             False, "limits")

    s2 = copy.deepcopy(samples)
    s2[normal_idx]["dv_req"] = 70
    run_case("限幅：差速超出 diff_dv_max", build_log(cfg, events, s2),
             False, "limits")

    # 故障因果
    s2 = copy.deepcopy(samples)
    for idx in high_idx:
        s2[idx]["duty_l"] = 1000
    run_case("故障因果：ENC_L_STALE 无高占空比证据",
             build_log(cfg, events, s2), False, "fault_causality")

    # 证据窗起点早于 stall_enable_tick：删去前 20 拍正常段并整体前移，使窗口起点=run+30
    s2 = [copy.deepcopy(samples[0])] + \
         [copy.deepcopy(x) for x in samples[21:]]
    for x in s2[1:]:
        x["tick"] -= 20
    c = copy.deepcopy(cfg)
    c["sample_count"] = len(s2)
    c["frozen_tick"] = s2[-1]["tick"]
    e2 = [{"tick": reset_tick - 20, "code": EVT_KEY_RESET, "arg0": 0, "arg1": 0}]
    run_case("故障因果：ENC 证据窗早于 stall_enable_tick",
             build_log(c, e2, s2), False, "fault_causality")

    s2 = copy.deepcopy(samples)
    s2[fault_idx]["stop_reason"] = REASON_NONE
    run_case("故障因果：FAULT 但原因为 NONE",
             build_log(cfg, events, s2), False, "fault_causality")

    c = copy.deepcopy(cfg)
    c["event_count"] = 0
    run_case("故障因果：FAULT 后再次 RUNNING 缺少 KEY_RESET 事件",
             build_log(c, [], samples), False, "fault_causality")

    s2 = copy.deepcopy(samples)
    for s in s2:
        if s["stop_reason"] == REASON_ENC_L_STALE:
            s["stop_reason"] = REASON_LINE_LOST
            s["state"] = STATE_STOPPED
    run_case("故障因果：LINE_LOST 无连续丢线历史",
             build_log(cfg, events, s2), False, "fault_causality")

    s2 = copy.deepcopy(samples)
    s2[fault_idx]["stop_reason"] = REASON_STALL
    run_case("故障因果：STALL 缺少连续高输出+低速证据",
             build_log(cfg, events, s2), False, "fault_causality")

    s2 = copy.deepcopy(samples)
    for i in range(fault_idx, len(s2)):
        if s2[i]["state"] == STATE_FAULT:
            s2[i]["state"] = STATE_STOPPED
            s2[i]["stop_reason"] = REASON_VISION_STALE
    run_case("故障因果：VISION_STALE 无停帧证据",
             build_log(cfg, events, s2), False, "fault_causality")

    s2 = copy.deepcopy(samples)
    s2[stop_idx]["stop_reason"] = REASON_STARTLINE_DONE
    run_case("故障因果：STARTLINE_DONE 无起跑线元素证据",
             build_log(cfg, events, s2), False, "fault_causality")

    # 安全零输出补充：guard_hold 非零 duty / 非动力模式 RUNNING 非零 duty
    s2 = copy.deepcopy(samples)
    s2[normal_idx]["flags"] |= FLAG_GUARD_HOLD
    run_case("安全零输出：guard_hold 但 duty 非零",
             build_log(cfg, events, s2), False, "safety_zero")

    c = copy.deepcopy(cfg)
    c["test_mode"] = 1
    c["sample_count"] = 3
    c["event_count"] = 0
    c["frozen_tick"] = 2
    ns = [make_sample(0, STATE_IDLE),
          make_sample(1, STATE_RUNNING, duty_l=100),
          make_sample(2, STATE_STOPPED, REASON_KEY_STOP)]
    run_case("安全零输出：非动力模式 RUNNING 仍输出 duty",
             build_log(c, [], ns), False, "safety_zero")

    # 版本/frozen_tick 一致性
    c = copy.deepcopy(cfg)
    c["frozen_tick"] = samples[-1]["tick"] + 1
    run_case("版本头：frozen_tick 与末样本不符", build_log(c, events, samples),
             False, "version")

    # 编码器一致性
    s2 = copy.deepcopy(samples)
    s2[normal_idx]["meas_l"] = 120
    run_case("编码器一致性：meas 与 enc 换算不符",
             build_log(cfg, events, s2), False, "encoder")

    # 记录级解析
    bad_frame = bytearray(base)
    # header 帧 102 字节 + event 帧 14 字节 -> 首条 sample 帧起点 116
    bad_frame[116 + 4 + 8] ^= 0x01
    run_case("解析：记录 CRC 错误", bytes(bad_frame), False, "parse")

    run_case("解析：文件截断", base[:-3], False, "parse")

    print("review_log selftest: PASS=%d FAIL=%d" % (passed, failed))
    return 0 if failed == 0 else 1


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="黑匣子日志不变量复盘（主机侧工具）")
    parser.add_argument("logfile", nargs="?", help="二进制日志文件路径")
    parser.add_argument("--max-gap-ticks", type=int, default=1,
                        help="允许的最大连续 tick 间隔（默认 1）")
    parser.add_argument("--selftest", action="store_true",
                        help="运行合成日志正/反例自测")
    parser.add_argument("--quiet", action="store_true",
                        help="只输出最终结果")
    args = parser.parse_args(argv)

    if args.selftest:
        return run_selftest()
    if not args.logfile:
        parser.print_usage(sys.stderr)
        return 2
    try:
        with open(args.logfile, "rb") as fh:
            data = fh.read()
    except OSError as exc:
        print("读取失败: %s" % exc, file=sys.stderr)
        return 2

    res = review_bytes(data, {"max_gap_ticks": args.max_gap_ticks})
    if args.quiet:
        print("PASS" if res["ok"] else "FAIL")
    else:
        print_report(res)
    return res["exit_code"]


if __name__ == "__main__":
    sys.exit(main())
