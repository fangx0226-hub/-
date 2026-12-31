# -*- coding: utf-8 -*-
"""Phase 5 P1 纯软件骨架主机侧检查（不依赖 Keil/硬件）。

覆盖：
  1. config/version.h 与 PARAM_VERSION 单一来源；
  2. blackbox 环缓冲/36B 样本/8B 事件/冻结/分步转储/DBG_LOG_EN 编译隔离；
  3. TEST_MODE_* 编译期开关与“非动力模式无电机解锁路径”静态证明；
  4. control/stop_mgr/scheduler 日志集成点；
  5. review_log.py --selftest 可执行且全部通过；
  6. 新增 C/H 文件符合 C89 基本纪律（无 //、无 float/double、无动态内存）。
运行：python tests/phase5_p1_software_check.py
"""
import os
import re
import subprocess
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


def read_text(rel):
    with open(os.path.join(ROOT, rel), "r", encoding="utf-8") as fh:
        return fh.read()


def strip_code(src):
    s = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
    s = re.sub(r'"(?:[^"\\]|\\.)*"', '""', s)
    return s


def func_body(code, name):
    m = re.search(r"\b" + re.escape(name) + r"\s*\([^)]*\)\s*\{", code)
    if not m:
        return ""
    start = m.end() - 1
    depth = 0
    i = start
    while i < len(code):
        if code[i] == "{":
            depth += 1
        elif code[i] == "}":
            depth -= 1
            if depth == 0:
                return code[start:i + 1]
        i += 1
    return ""


def extract_if_block(src, marker):
    """提取 #if 行含 marker 的首个条件块（返回 then_body, else_body）。"""
    lines = src.splitlines()
    start = None
    for i, line in enumerate(lines):
        st = line.strip()
        if st.startswith("#if") and marker in line:
            start = i
            break
    if start is None:
        return None, None
    depth = 0
    in_else = False
    then_lines = []
    else_lines = []
    for line in lines[start:]:
        st = line.strip()
        if st.startswith("#if"):
            depth += 1
            if depth == 1:
                continue
        elif st.startswith("#endif"):
            depth -= 1
            if depth == 0:
                break
        elif st.startswith("#else") and depth == 1:
            in_else = True
            continue
        if depth >= 1:
            if in_else:
                else_lines.append(line)
            else:
                then_lines.append(line)
    return "\n".join(then_lines), "\n".join(else_lines)


# ---------------------------------------------------------------------
# 1. 版本与参数版本单一来源
# ---------------------------------------------------------------------
version_h = read_text("config/version.h")
types_raw = read_text("config/app_types.h")
check("version.h 定义固件版本三段", all(
    ("#define %s" % k) in version_h
    for k in ("FW_VERSION_MAJOR", "FW_VERSION_MINOR", "FW_VERSION_PATCH")))
check("version.h 定义 BUILD_ID", re.search(r'#define\s+BUILD_ID\s+"[^"]+"', version_h) is not None)
check("version.h 定义 PARAM_VERSION", "#define PARAM_VERSION" in version_h)
check("app_types.h 引入 version.h 且不再重复定义 PARAM_VERSION",
      '#include "version.h"' in types_raw
      and re.search(r"#define\s+PARAM_VERSION\b", types_raw) is None)
check("PARAM_VERSION 全仓仅 version.h 定义",
      sum(1 for base, _dirs, files in os.walk(ROOT) for f in files
          if f.endswith((".c", ".h"))
          for line in open(os.path.join(base, f), encoding="utf-8", errors="ignore")
          if re.search(r"^\s*#define\s+PARAM_VERSION\b", line)) == 1)

# ---------------------------------------------------------------------
# 2. hal_config 开关
# ---------------------------------------------------------------------
hal_cfg = read_text("config/hal_config.h")
check("hal_config 定义 DBG_LOG_EN/LOG_RING_N/LOG_EVENT_N",
      all(k in hal_cfg for k in ("#define DBG_LOG_EN", "#define LOG_RING_N",
                                 "#define LOG_EVENT_N")))
check("LOG_RING_N 默认 256（允许 128 降档）",
      re.search(r"#define\s+LOG_RING_N\s+(256|128)u", hal_cfg) is not None)
check("hal_config 定义全部 TEST_MODE_*",
      all(("#define TEST_MODE_%s" % name) in hal_cfg
          for name in ("NONE", "CAMERA", "OBSERVE", "ENCODER", "SERVO",
                       "BENCH", "TRACK_LOW", "RUN")))
check("默认 TEST_MODE 为最安全 CAMERA",
      re.search(r"#define\s+TEST_MODE\s+TEST_MODE_CAMERA\b", hal_cfg) is not None)
check("TEST_MODE 非法值编译期 #error", '#error "TEST_MODE invalid"' in hal_cfg)
powered_block, nonpowered_block = extract_if_block(
    hal_cfg, "TEST_MODE == TEST_MODE_BENCH")
check("TEST_MODE_POWERED 仅 BENCH/TRACK_LOW/RUN 为 1",
      powered_block is not None
      and "TEST_MODE == TEST_MODE_TRACK_LOW" in powered_block
      and "TEST_MODE == TEST_MODE_RUN" in powered_block
      and "#define TEST_MODE_POWERED   1" in powered_block
      and "TEST_MODE_POWERED   0" in nonpowered_block)

# ---------------------------------------------------------------------
# 3. blackbox 静态契约
# ---------------------------------------------------------------------
bb_h = read_text("control/blackbox.h")
bb_c_raw = read_text("control/blackbox.c")
bb_c = strip_code(bb_c_raw)
check("blackbox 样本/事件/头长度 36/8/96",
      all(x in bb_h for x in ("LOG_SAMPLE_BYTES     36u",
                              "LOG_EVENT_BYTES      8u",
                              "LOG_HEADER_BYTES     96u")))
check("blackbox API 完整", all(
    (name + "(") in bb_h for name in
    ("log_init", "log_session_reset", "log_sample_10ms", "log_event",
     "log_freeze", "log_dump_step", "log_available", "log_set_tx_sink")))
check("DBG_LOG_EN=0 时 API 折叠为空宏",
      "#define log_sample_10ms(s)" in bb_h
      and "#define log_freeze()" in bb_h
      and "#define log_dump_step()" in bb_h)
bb_then, bb_else = extract_if_block(bb_c, "DBG_LOG_EN != 0")
check("blackbox.c 全实现受 DBG_LOG_EN 包裹",
      bb_then is not None and "log_dump_step" in bb_then
      and "blackbox_disabled_t" in bb_else
      and "log_dump_step" not in bb_else)
check("样本环/事件环为 XDATA 定长数组",
      "XDATA uint8 s_sample_ring[LOG_RING_N][LOG_SAMPLE_BYTES]" in bb_c
      and "XDATA uint8 s_event_ring[LOG_EVENT_N][LOG_EVENT_BYTES]" in bb_c)
check("blackbox 记录头含 SCBB/固件/BUILD_ID/参数版本",
      "LOG_MAGIC_SCBB" in bb_h and "LOG_MAGIC_SCBB" in bb_c
      and "s_build_id" in bb_c
      and "FW_VERSION_MAJOR" in bb_c and "PARAM_VERSION" in bb_c)
check("blackbox 协议格式版本为 2（含堵转参数扩展）",
      "#define LOG_FORMAT_VERSION   2u" in bb_h
      and "stall_tick_confirm" in bb_h and "stall_enable_tick" in bb_h
      and "s_cfg.stall_tick_confirm" in bb_c
      and "s_cfg.stall_enable_tick" in bb_c)
freeze_body = func_body(bb_c, "log_freeze")
check("log_freeze 幂等冻结并快照计数",
      "s_frozen = 1u" in freeze_body and "s_dump_smp_count" in freeze_body
      and "s_dump_ev_count" in freeze_body and "s_dump_total" in freeze_body)
dump_body = func_body(bb_c, "log_dump_step")
check("log_dump_step 停稳态门控 + 分步发送 + 结束返回 0",
      "CAR_STOPPED" in dump_body and "CAR_FAULT" in dump_body
      and "motor_pwm_all_zero()" in dump_body
      and "s_sink(s_tx_buf, total_len)" in dump_body
      and "return 0u" in dump_body)
check("blackbox 无 printf/malloc/浮点",
      "printf" not in bb_c and "malloc" not in bb_c
      and re.search(r"\b(float|double)\b", bb_c) is None)

# ---------------------------------------------------------------------
# 4. 非动力模式编译期无电机解锁路径
# ---------------------------------------------------------------------
motor_c = strip_code(read_text("hal/motor_drv.c"))
motor_powered, motor_else = extract_if_block(motor_c, "TEST_MODE_POWERED != 0")
check("motor_unlock 定义位于 TEST_MODE_POWERED 块内",
      motor_powered is not None
      and "void motor_unlock(void)" in motor_powered
      and "s_lock = 0u" in motor_powered
      and "motor_unlock" not in (motor_else or ""))

outlet_c_raw = read_text("control/outlet.c")
outlet_c = strip_code(outlet_c_raw)
outlet_pow, outlet_nopow = extract_if_block(outlet_c, "TEST_MODE_POWERED != 0")
check("outlet_publish 动力分支才包含解锁与写电机",
      outlet_pow is not None and "motor_unlock();" in outlet_pow
      and "motor_set(" in outlet_pow and "servo_set_pulse(" in outlet_pow)
check("outlet 非动力分支无 motor_unlock/motor_set，仅强制锁零",
      outlet_nopow is not None
      and "motor_unlock" not in outlet_nopow
      and "motor_set" not in outlet_nopow
      and "motor_stop_lock()" in outlet_nopow)
check("非动力 outlet 不每 tick wheel_pi_reset（保留 meas/假设输出）",
      outlet_nopow is not None and "wheel_pi_reset" not in outlet_nopow)
wheel_c = strip_code(read_text("control/wheel_pi.c"))
check("非动力模式编译期禁用堵转判定",
      "TEST_MODE_POWERED" in wheel_c and "stall_enabled = 0u;" in wheel_c)
servo_then, servo_else = extract_if_block(outlet_c, "TEST_MODE == TEST_MODE_SERVO")
check("outlet_servo_test 仅 SERVO 模式生成且不含电机调用",
      servo_then is not None and "void outlet_servo_test" in servo_then
      and "servo_set_pulse(" in servo_then
      and "motor_set" not in servo_then
      and "motor_unlock" not in servo_then)

tm_c = strip_code(read_text("app/test_modes.c"))
check("test_modes 不直调 motor_set/motor_unlock/servo_set_pulse",
      all(fn not in tm_c for fn in ("motor_set", "motor_unlock", "servo_set_pulse")))
check("test_modes SERVO 模式经 outlet_servo_test 扫掠",
      "outlet_servo_test" in tm_c and "TEST_MODE_SERVO" in tm_c)

# ---------------------------------------------------------------------
# 5. 日志集成点
# ---------------------------------------------------------------------
ctrl_c = strip_code(read_text("control/control.c"))
check("control 记录样本/冻结/会话重置",
      "log_sample_10ms(&s_log_s)" in ctrl_c and "log_freeze()" in ctrl_c
      and "log_session_reset()" in ctrl_c)
check("control 离开 RUNNING 才冻结核对（含同 tick 进即故障）",
      "old_state == CAR_RUNNING" in ctrl_c
      and "entered_run" in ctrl_c and "st != CAR_RUNNING" in ctrl_c)
check("control 堵转标志在 outlet 清零前快照",
      "stall_snap = wheel_pi_stall_any()" in ctrl_c
      and "LOG_FLAG_STALL" in ctrl_c)
stop_c = strip_code(read_text("control/stop_mgr.c"))
check("stop_mgr KEY3 复位写 KEY_RESET 事件",
      "log_event(LOG_EVT_KEY_RESET" in stop_c)
sched_c = strip_code(read_text("app/scheduler.c"))
check("scheduler 初始化日志/测试模式并分步转储",
      "log_init()" in sched_c and "test_modes_init()" in sched_c
      and "test_modes_10ms(now_tick)" in sched_c
      and "log_dump_step()" in sched_c
      and "motor_pwm_all_zero()" in sched_c)
check("scheduler 分步转储受停机态门控",
      "stop_mgr_state() == CAR_STOPPED" in sched_c
      and "stop_mgr_state() == CAR_FAULT" in sched_c)
check("scheduler 已绑定黑匣子转储 sink 到调试串口接口",
      "log_set_tx_sink(scheduler_log_tx_sink)" in sched_c
      and "debug_uart_send_bytes(data, len)" in sched_c)
hal_h = read_text("hal/hal_drivers.h")
du_c = strip_code(read_text("hal/debug_uart.c"))
check("调试串口占位实现标注 TODO(LOCK) 且反压返回 0",
      "debug_uart_send_bytes" in hal_h
      and "TODO(LOCK)" in read_text("hal/debug_uart.c")
      and "return 0u;" in du_c)
check("motor_unlock 声明仅在动力模式暴露",
      "#if (TEST_MODE_POWERED != 0)" in hal_h
      and "void  motor_unlock(void);" in hal_h)

# ---------------------------------------------------------------------
# 6. 新文件 C89 纪律与 review_log 自测
# ---------------------------------------------------------------------
new_files = ["config/version.h", "control/blackbox.h", "control/blackbox.c",
             "app/test_modes.h", "app/test_modes.c", "hal/debug_uart.c"]
for rel in new_files:
    src = read_text(rel)
    check("%s 无 // 注释" % rel, "//" not in src)
    check("%s 无 float/double" % rel,
          re.search(r"\b(float|double)\b", strip_code(src)) is None)
    check("%s 无动态内存" % rel,
          re.search(r"\b(malloc|calloc|realloc|free)\b", strip_code(src)) is None)
check("blackbox.c 块顶声明风格（无 for(int/C99 声明）",
      re.search(r"for\s*\(\s*(int|uint\d+|int\d+)\s+", bb_c) is None)

review_path = os.path.join(ROOT, "tools", "review_log.py")
try:
    proc = subprocess.run([sys.executable, "-I", review_path, "--selftest"],
                          cwd=ROOT, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, timeout=60)
    out = proc.stdout.decode("utf-8", "replace")
    if "FAIL=0" not in out:
        out = proc.stdout.decode("gbk", "replace")
    check("review_log.py --selftest 退出码 0 且 FAIL=0",
          proc.returncode == 0 and "FAIL=0" in out, out[-400:])
except Exception as exc:  # pragma: no cover
    check("review_log.py --selftest 可运行", False, str(exc))

print("总计: PASS=%d FAIL=%d" % (PASS, FAIL))
sys.exit(0 if FAIL == 0 else 1)
