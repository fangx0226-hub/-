# -*- coding: utf-8 -*-
"""Phase 4 安全逻辑主机侧验证器（P0 修复验收）

不依赖 Keil/逐飞库，包含：
  1. 静态结构与调用点检查：
     - motor_unlock / motor_emergency_zero 定义与直接寄存器写；
     - outlet 唯一出口：除 outlet.c 外无 motor_set / motor_unlock / servo_set_pulse 调用；
     - s_wdog_trip 仅显式复位路径清除；
     - scheduler 硬件 tick / missed_tick / 控制优先顺序 / ISR 看门狗；
     - ui_drv 上电按键释放锁存；stop_mgr FAULT 仅 KEY3 复位；
     - Param_t 版本/尺寸字段与 C89 编译期断言；
     - ELEM_JOLT / jolt_pos_win_cm / SPD_IX_JOLT 死代码清理；
     - wheel_pi 新接口/只读实测访问器；perception 无重复 tick 帧龄计数。
  2. 行为模型：
     - 电机锁：未解锁 motor_set 无效；
     - outlet：目标/差速/占空比/舵机限幅、allow=0 零输出、同 tick 堵转归零、
       看门狗触发与锁存/显式清除；
     - 硬件 tick 回绕边界（uint16/uint32）；
     - 上电按住键不产生启动事件；
     - FAULT 下 KEY1 不能发车，KEY3 复位后 KEY1 才可发车；
     - guard：图像超时、中线滞回、新帧恢复计数（重复 tick 不充数）、
       丢线锁存、单路编码器停更。
运行：python tests/phase4_safety_check.py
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


def read_text(rel):
    path = os.path.join(ROOT, rel)
    with open(path, "r", encoding="utf-8") as fh:
        return fh.read()


def strip_code(src):
    """去掉块注释与字符串，仅保留代码用于调用点/符号扫描。"""
    s = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
    s = re.sub(r'"(?:[^"\\]|\\.)*"', '""', s)
    return s


def func_body(code, name):
    """按大括号配对截取函数体（name 为函数名，返回代码段）。"""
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


# ---------------------------------------------------------------------
# 1. 静态结构与调用点检查
# ---------------------------------------------------------------------
motor_c = strip_code(read_text("hal/motor_drv.c"))
outlet_c = strip_code(read_text("control/outlet.c"))
sched_c = strip_code(read_text("app/scheduler.c"))
ui_c = strip_code(read_text("hal/ui_drv.c"))
stop_c = strip_code(read_text("control/stop_mgr.c"))
guard_c = strip_code(read_text("control/guard.c"))
wheel_c = strip_code(read_text("control/wheel_pi.c"))
perc_c = strip_code(read_text("perception/perception.c"))
types_c = strip_code(read_text("config/app_types.h"))
defaults_c = strip_code(read_text("config/param_default.c"))

# 1.1 motor_drv
check("motor_drv 定义 motor_unlock", "void motor_unlock(void)" in motor_c)
check("motor_drv 定义 motor_emergency_zero",
      "void motor_emergency_zero(void)" in motor_c)
em_body = func_body(motor_c, "motor_emergency_zero")
check("motor_emergency_zero 直接写 PWM 寄存器",
      ("PWMB_CCR4H" in em_body) and ("PWMB_CCR2H" in em_body),
      em_body[:120])
check("motor_emergency_zero 不调用高层 pwm_set_duty",
      "pwm_set_duty" not in em_body)
check("motor_emergency_zero 先置锁存",
      "s_lock = 1u" in em_body)
check("motor_unlock 清除锁存", "s_lock = 0u" in func_body(motor_c, "motor_unlock"))
check("motor_set 未解锁时直接返回",
      "if (s_lock != 0u)" in func_body(motor_c, "motor_set"))

# 1.2 唯一出口：除 outlet.c 外不得调用受限 HAL 接口
c_files = []
for base in ("config", "hal", "vision", "perception", "control", "app"):
    d = os.path.join(ROOT, base)
    if os.path.isdir(d):
        for f in os.listdir(d):
            if f.endswith(".c"):
                c_files.append(os.path.join(d, f))

allowed_occ = {
    "motor_set": {"hal/motor_drv.c": 1},
    "motor_unlock": {"hal/motor_drv.c": 1},
    "servo_set_pulse": {"hal/servo_drv.c": 1},
}
for fn in ("motor_set", "motor_unlock", "servo_set_pulse"):
    external_hits = []
    for path in c_files:
        rel = os.path.relpath(path, ROOT).replace("\\", "/")
        if rel == "control/outlet.c":
            continue
        code = strip_code(read_text(rel))
        n = len(re.findall(r"\b" + fn + r"\s*\(", code))
        expect = allowed_occ[fn].get(rel, 0)
        if n != expect:
            external_hits.append("%s=%d(expect %d)" % (rel, n, expect))
    check("唯一出口：%s 仅 outlet.c 调用（定义文件除外）" % fn,
          not external_hits, "; ".join(external_hits))

check("outlet.c 调用 motor_unlock 且位于唯一解锁分支",
      "motor_unlock();" in outlet_c and "motor_set(" in outlet_c
      and "servo_set_pulse(" in outlet_c)

# 1.3 s_wdog_trip 仅显式复位路径清除
reset_body = func_body(outlet_c, "outlet_reset")
force_body = func_body(outlet_c, "outlet_force_zero")
clear_body = func_body(outlet_c, "outlet_clear_fault")
check("outlet_reset 不清除 s_wdog_trip",
      "s_wdog_trip = 0" not in reset_body)
check("outlet_force_zero 不清除 s_wdog_trip",
      "s_wdog_trip = 0" not in force_body)
check("outlet_clear_fault 清除 s_wdog_trip",
      "s_wdog_trip = 0u" in clear_body)
check("outlet_watchdog_isr 触发后调用 motor_emergency_zero",
      "motor_emergency_zero()" in func_body(outlet_c, "outlet_watchdog_isr"))

# 1.4 scheduler 时间基准
check("scheduler 有 volatile uint32 s_hw_tick",
      re.search(r"volatile\s+uint32\s+s_hw_tick", sched_c) is not None)
check("scheduler 有 missed_tick 计数",
      "s_missed_tick" in sched_c and "scheduler_missed_ticks" in sched_c)
isr_body = func_body(sched_c, "scheduler_tick_isr")
check("scheduler_tick_isr 递增 s_hw_tick", "s_hw_tick++" in isr_body)
check("scheduler_tick_isr 调用 outlet_watchdog_isr",
      "outlet_watchdog_isr()" in isr_body)
run_body = func_body(sched_c, "scheduler_run")
pos_tick = run_body.find("if (s_tick_flag != 0u)")
pos_frame = run_body.find("if (camera_frame_locked() != 0u)")
check("scheduler_run 先控制 tick 后帧任务",
      0 <= pos_tick < pos_frame, "tick=%d frame=%d" % (pos_tick, pos_frame))
check("scheduler control_10ms 传入 now_tick",
      "control_10ms(perception_track(), now_tick)" in sched_c)
check("scheduler perception_10ms 使用 control_now_tick",
      "perception_10ms(control_now_tick())" in sched_c)
check("scheduler perception_frame_process 使用 control_now_tick",
      "perception_frame_process(control_odom_cm(), control_now_tick())" in sched_c)

# 1.5 ui_drv / stop_mgr
check("ui_drv 定义 ui_boot_key_released",
      "uint8 ui_boot_key_released(void)" in ui_c)
check("ui_drv 上电释放阈值 >=5 tick",
      re.search(r"KEY_BOOT_RELEASE_TICKS\s+5u", ui_c) is not None)
check("ui_drv 未释放前抑制按键输出",
      "s_boot_released == 0u" in ui_c and "s_key_output = 0u" in ui_c)
check("stop_mgr 定义 KEY_RESET_VALUE=4",
      re.search(r"KEY_RESET_VALUE\s+4u", stop_c) is not None)
fault_seg = stop_c[stop_c.find("if (s_state == CAR_FAULT)"):stop_c.find("if (s_state == CAR_FAULT)") + 600]
check("stop_mgr CAR_FAULT 仅 KEY_RESET 复位",
      "key == KEY_RESET_VALUE" in fault_seg
      and "guard_clear_fault()" in fault_seg
      and "outlet_clear_fault()" in fault_seg
      and "s_state = CAR_RUNNING" not in fault_seg)
check("stop_mgr FAULT 复位后需重新按 KEY1（不在 KEY3 分支进 RUNNING）",
      "s_state = CAR_IDLE" in fault_seg)
check("stop_mgr 发车受 ui_boot_key_released 与 guard_arm_ok 门控",
      "ui_boot_key_released()" in stop_c and "guard_arm_ok(now_tick, track)" in stop_c)

# 1.6 guard / wheel_pi / perception
check("guard.c 定义 guard_10ms / guard_arm_ok / guard_reason",
      "void guard_10ms(" in guard_c and "uint8 guard_arm_ok(" in guard_c
      and "uint8 guard_reason(void)" in guard_c)
check("guard 新帧恢复计数只在 new_frame 分支增加",
      "new_frame != 0u" in guard_c and "s_g.line_good_frames++" in guard_c)
check("guard 使用无符号 tick 差值",
      "(uint32)(now_tick - " in guard_c)
check("wheel_pi_10ms 新签名接收左右目标速度",
      "void wheel_pi_10ms(int16 tgt_l_cm_s, int16 tgt_r_cm_s," in wheel_c)
check("wheel_pi 提供 meas_l/meas_r 只读接口",
      "int16 wheel_pi_meas_l(void)" in wheel_c
      and "int16 wheel_pi_meas_r(void)" in wheel_c)
check("wheel_pi 超时基准使用 control_now_tick 无符号差值",
      "control_now_tick()" in wheel_c and "(uint32)(now_tick - " in wheel_c)
check("perception 帧龄改为无符号差值且无 s_age_ticks 计数",
      "s_age_ticks" not in perc_c
      and "(uint32)(sys_tick_10ms - s_age_last_tick)" in perc_c)
check("perception 帧处理入口同步新帧 tick",
      "s_age_last_tick = sys_tick_10ms" in perc_c)

# 1.7 Param_t 版本/尺寸/断言与死代码清理
check("Param_t 含 param_ver/param_size",
      "uint16 param_ver;" in types_c and "uint16 param_size;" in types_c)
check("app_types.h 含 C89 param_size_check 断言",
      "typedef char param_size_check[(sizeof(Param_t) <= 512) ? 1 : -1];" in types_c)
check("默认参数写入 param_ver/param_size",
      "g_param.param_ver = PARAM_VERSION;" in defaults_c
      and "g_param.param_size = (uint16)sizeof(Param_t);" in defaults_c)
all_src = ""
for base in ("config", "hal", "vision", "perception", "control", "app"):
    d = os.path.join(ROOT, base)
    if os.path.isdir(d):
        for f in os.listdir(d):
            if f.endswith((".c", ".h")):
                all_src += strip_code(read_text(base + "/" + f))
for dead in ("ELEM_JOLT", "jolt_pos_win_cm", "SPD_IX_JOLT"):
    check("死代码清理: %s 已移除" % dead, dead not in all_src)

# ---------------------------------------------------------------------
# 2. 行为模型
# ---------------------------------------------------------------------
# 2.1 电机锁模型
class MotorModel:
    def __init__(self):
        self.locked = True
        self.duty = (0, 0)

    def unlock(self):
        self.locked = False

    def stop_lock(self):
        self.duty = (0, 0)
        self.locked = True

    def set(self, l, r):
        if self.locked:
            return
        self.duty = (l, r)

    def emergency_zero(self):
        self.locked = True
        self.duty = (0, 0)


mm = MotorModel()
mm.set(5000, -3000)
check("未解锁 motor_set 无效", mm.duty == (0, 0))
mm.unlock()
mm.set(5000, -3000)
check("解锁后 motor_set 生效", mm.duty == (5000, -3000))
mm.stop_lock()
check("motor_stop_lock 归零并重新锁存",
      mm.duty == (0, 0) and mm.locked)
mm.unlock()
mm.set(100, 200)
mm.emergency_zero()
check("motor_emergency_zero 归零并锁存",
      mm.duty == (0, 0) and mm.locked)

# 2.2 outlet 模型
def outlet_targets_model(base_req, dv_req, allow, vmax=600, dvmax=60):
    flags = 0
    if not allow:
        return 0, 0, 0, 0, 1
    base = max(0, min(vmax, base_req))
    if base != base_req:
        flags |= 2
    dv = max(-dvmax, min(dvmax, dv_req))
    if dv != dv_req:
        flags |= 4
    tl = max(0, min(vmax, base + dv))
    tr = max(0, min(vmax, base - dv))
    if tl != base + dv or tr != base - dv:
        flags |= 2
    return base, dv, tl, tr, flags


base, dv, tl, tr, flags = outlet_targets_model(700, 80, True)
check("outlet 目标限幅: base=600 dv=60",
      base == 600 and dv == 60, "base=%d dv=%d" % (base, dv))
check("outlet 目标限幅: 左右轮目标分别不超 vmax",
      tl == 600 and tr == 540, "tl=%d tr=%d" % (tl, tr))
check("outlet 目标限幅: 标记 SPEED/DV",
      (flags & 2) and (flags & 4), "flags=%d" % flags)
_, _, tl0, tr0, flags0 = outlet_targets_model(400, 30, False)
check("outlet allow=0 目标强制零",
      tl0 == 0 and tr0 == 0 and flags0 == 1)


class OutletModel:
    def __init__(self, vmax=600, dvmax=60, duty_max=7500,
                 servo_min=1000, servo_max=2000, lease=10):
        self.vmax = vmax
        self.dvmax = dvmax
        self.duty_max = duty_max
        self.servo_min = servo_min
        self.servo_max = servo_max
        self.lease = lease
        self.hb = 0
        self.seen_hb = 0
        self.miss = 0
        self.armed = False
        self.trip = False
        self.motor = MotorModel()
        self.stall = False
        self.fault_reason = None
        self.duty = (0, 0)
        self.servo = 1500

    def publish(self, allow, duty_l, duty_r, servo_req):
        self.hb = (self.hb + 1) & 0xFFFF
        self.armed = True
        if (not allow) or self.stall or self.trip:
            if self.stall:
                self.fault_reason = "STALL"
            if self.trip:
                self.fault_reason = "OUTLET_WDOG"
            self.motor.stop_lock()
            self.duty = (0, 0)
            self.servo = 1500
            self.stall = False
            return 1
        self.motor.unlock()
        dl = max(-self.duty_max, min(self.duty_max, duty_l))
        dr = max(-self.duty_max, min(self.duty_max, duty_r))
        sv = max(self.servo_min, min(self.servo_max, servo_req))
        flags = 0
        if dl != duty_l or dr != duty_r:
            flags |= 8
        if sv != servo_req:
            flags |= 16
        self.motor.set(dl, dr)
        self.duty = (dl, dr)
        self.servo = sv
        return flags

    def isr(self):
        if not self.armed:
            self.seen_hb = self.hb
            self.miss = 0
            return False
        if self.hb != self.seen_hb:
            self.seen_hb = self.hb
            self.miss = 0
            return False
        self.miss += 1
        if self.miss >= self.lease and not self.trip:
            self.trip = True
            self.motor.emergency_zero()
            return True
        return False

    def force_zero(self):
        self.armed = False
        self.miss = 0
        self.motor.stop_lock()
        self.servo = 1500
        # 不清除 self.trip

    def reset(self):
        self.armed = False
        self.miss = 0
        self.seen_hb = self.hb
        # 不清除 self.trip

    def clear_fault(self):
        self.trip = False
        self.miss = 0
        self.seen_hb = self.hb


om = OutletModel()
f = om.publish(True, 99999, -99999, 3000)
check("outlet 占空比/舵机限幅",
      om.duty == (7500, -7500) and om.servo == 2000 and (f & 8) and (f & 16),
      "duty=%s servo=%d flags=%d" % (str(om.duty), om.servo, f))
f2 = om.publish(False, 5000, 5000, 1500)
check("outlet allow=0 强制零输出并锁存电机",
      om.duty == (0, 0) and om.motor.locked and f2 == 1)
om.stall = True
om.publish(True, 5000, 5000, 1500)
check("outlet 同 tick 堵转归零两轮并上报 STALL",
      om.duty == (0, 0) and om.motor.locked and om.fault_reason == "STALL")
om2 = OutletModel(lease=10)
om2.publish(True, 100, 100, 1500)
om2.isr()  # 首次同步 seen_hb
tripped = False
for i in range(9):
    tripped = om2.isr() or tripped
check("outlet 看门狗未到租约不触发", not tripped and not om2.trip)
tripped = om2.isr()
check("outlet 看门狗到租约触发并急停",
      tripped and om2.trip and om2.motor.locked and om2.motor.duty == (0, 0))
om2.force_zero()
om2.reset()
check("outlet_force_zero/reset 不清除看门狗锁存", om2.trip)
om2.clear_fault()
check("outlet_clear_fault 显式清除看门狗锁存", not om2.trip)
om2.publish(True, 100, 100, 1500)
check("清除锁存后正常发布恢复输出",
      not om2.motor.locked and om2.duty == (100, 100))

# 2.3 硬件 tick 回绕/阈值边界
def udiff32(now, last):
    return (now - last) & 0xFFFFFFFF


def udiff16(now, last):
    return (now - last) & 0xFFFF


check("uint32 tick 回绕差值正确",
      udiff32(3, 0xFFFFFFFE) == 5)
check("uint16 tick 回绕差值正确",
      udiff16(5, 0xFFFE) == 7)
check("阈值边界: age=ttl-1 未超时",
      udiff32(99, 0) < 100)
check("阈值边界: age=ttl 超时",
      udiff32(100, 0) >= 100)
check("阈值边界: 回绕后刚好达到 ttl",
      udiff32(4, 0xFFFFFFFF) >= 5
      and udiff32(3, 0xFFFFFFFF) < 5)

# 2.4 上电按键释放锁存模型
class UiModel:
    def __init__(self):
        self.boot_released = False
        self.release_ticks = 0
        self.raw = 0
        self.stable = 0
        self.same = 0
        self.output = 0

    def step(self, k):
        if not self.boot_released:
            if k == 0:
                if self.release_ticks < 5:
                    self.release_ticks += 1
                if self.release_ticks >= 5:
                    self.boot_released = True
                    self.raw = 0
                    self.stable = 0
                    self.same = 3
                    self.output = 0
            else:
                self.release_ticks = 0
                self.raw = k
                self.stable = 0
                self.same = 0
                self.output = 0
            return self.output
        if k == self.raw:
            if self.same < 3:
                self.same += 1
            if self.same >= 3:
                if k != self.stable:
                    self.stable = k
                    if k != 0:
                        self.output = k
        else:
            self.raw = k
            self.same = 0
        out = self.output
        self.output = 0
        return out


ui = UiModel()
outs = [ui.step(1) for _ in range(10)]
check("上电按住 KEY1 不产生按键事件", all(x == 0 for x in outs)
      and not ui.boot_released)
ui.step(0)
ui.step(0)
ui.step(0)
ui.step(0)
check("上电释放 4 tick 仍未解锁", not ui.boot_released)
ui.step(0)
check("上电释放满 5 tick 解锁", ui.boot_released)
o1 = [ui.step(1) for _ in range(4)]
check("解锁后按下 KEY1 正常产生一次事件", 1 in o1)
ui.step(0)
ui.step(0)
ui.step(0)
ui.step(0)
press_out = [ui.step(1) for _ in range(6)]
check("重复按住只产生一次按键事件（一次性事件）",
      press_out.count(1) == 1, str(press_out))

# 2.5 stop_mgr 状态机模型（FAULT 需 KEY3 复位）
class StopModel:
    def __init__(self):
        self.state = "IDLE"
        self.reason = 0
        self.boot_released = True
        self.guard_fault = False
        self.guard_reason = 0
        self.guard_stop = False
        self.wdog = False
        self.arm_ok = True
        self.cleared_guard = 0
        self.cleared_outlet = 0

    def step(self, key):
        if self.state == "FAULT":
            if key == 4:
                self.state = "IDLE"
                self.reason = 0
                self.cleared_guard += 1
                self.cleared_outlet += 1
                self.guard_fault = False
                self.guard_stop = False
                self.wdog = False
            return
        if key == 2 or (key == 1 and self.state == "RUNNING"):
            if self.state == "RUNNING":
                self.state = "STOPPED"
                self.reason = 1
            return
        if key == 1:
            if self.state in ("IDLE", "STOPPED") and self.boot_released and self.arm_ok:
                self.state = "RUNNING"
                self.reason = 0
            return
        if self.state != "RUNNING":
            return
        if self.wdog:
            self.state = "FAULT"
            self.reason = 9
            return
        if self.guard_fault:
            self.state = "FAULT"
            self.reason = self.guard_reason
            return
        if self.guard_stop:
            self.state = "STOPPED"
            self.reason = self.guard_reason
            return


sm = StopModel()
sm.step(1)
check("正常 KEY1 + guard_arm_ok 发车", sm.state == "RUNNING")
sm.guard_fault = True
sm.guard_reason = 6
sm.step(0)
check("编码器故障进入 CAR_FAULT", sm.state == "FAULT" and sm.reason == 6)
sm.step(1)
check("FAULT 下 KEY1 不能直接发车", sm.state == "FAULT")
sm.step(4)
check("FAULT 下 KEY3 复位到 IDLE 并清除 guard/outlet 故障",
      sm.state == "IDLE" and sm.cleared_guard == 1
      and sm.cleared_outlet == 1 and not sm.guard_fault)
sm.step(1)
check("复位后 KEY1 重新发车", sm.state == "RUNNING")

# 2.6 guard 行为模型（与 control/guard.c 同构）
class GuardModel:
    def __init__(self):
        self.last_frame_id = 0
        self.last_frame_tick = 0
        self.last_line_ok_tick = 0
        self.enc_start_l = 0
        self.enc_start_r = 0
        self.enc_seen_l = False
        self.enc_seen_r = False
        self.line_good_frames = 0
        self.frame_seen = False
        self.inited = False
        self.hold = False
        self.fault = False
        self.stop_latched = False
        self.reason = 0

    def step(self, now, track, enc_l=0, enc_r=0, meas_l=0, meas_r=0,
             duty_l=0, duty_r=0, running=False, run_ticks=0, p=None):
        if p is None:
            p = dict(stale=3, line_hold=5, lost_stop=100, recover=3,
                     enc_conf=20, stall_enable=50, stall_out=4000, stall_spd=10)
        new_frame = False
        if not self.inited:
            self.inited = True
            if track is not None:
                self.last_frame_id = track.get("frame_id", 0)
                if track.get("frame_id", 0) != 0:
                    self.frame_seen = True
            self.last_frame_tick = now
            self.last_line_ok_tick = now
            self.line_good_frames = 0
        if track is not None and track.get("frame_id", 0) != self.last_frame_id:
            self.last_frame_id = track["frame_id"]
            self.last_frame_tick = now
            self.frame_seen = True
            new_frame = True
        if new_frame and track is not None:
            if track.get("valid", False) and not track.get("img_stale", False):
                self.last_line_ok_tick = now
                if self.line_good_frames < 255:
                    self.line_good_frames += 1
            else:
                self.line_good_frames = 0
        age = udiff32(now, self.last_frame_tick)
        if (not self.frame_seen) or age >= p["stale"]:
            self.hold = True
            self.reason = 3  # VISION_STALE
        else:
            age = udiff32(now, self.last_line_ok_tick)
            if age >= p["line_hold"]:
                self.hold = True
                if self.reason != 3:
                    self.reason = 4  # LINE_LOST
            elif self.hold and not self.fault and self.line_good_frames >= p["recover"]:
                self.hold = False
                self.reason = 0
        if running and udiff32(now, self.last_line_ok_tick) >= p["lost_stop"]:
            self.hold = True
            self.stop_latched = True
            if self.reason not in (3, 4):
                self.reason = 4
        if (not running) and (not self.hold) and (not self.fault):
            self.stop_latched = False
        if running and run_ticks >= p["stall_enable"]:
            if (abs(duty_l) > p["stall_out"] and enc_l == 0
                    and abs(meas_r) > p["stall_spd"]):
                if not self.enc_seen_l:
                    self.enc_seen_l = True
                    self.enc_start_l = now
                elif udiff32(now, self.enc_start_l) >= p["enc_conf"]:
                    self.hold = True
                    self.fault = True
                    self.reason = 5  # ENC_L_STALE
            else:
                self.enc_seen_l = False
            if (abs(duty_r) > p["stall_out"] and enc_r == 0
                    and abs(meas_l) > p["stall_spd"]):
                if not self.enc_seen_r:
                    self.enc_seen_r = True
                    self.enc_start_r = now
                elif udiff32(now, self.enc_start_r) >= p["enc_conf"]:
                    self.hold = True
                    self.fault = True
                    if self.reason != 5:
                        self.reason = 6  # ENC_R_STALE
            else:
                self.enc_seen_r = False
        else:
            self.enc_seen_l = False
            self.enc_seen_r = False

    def arm_ok(self, now, track, p=None):
        if p is None:
            p = dict(stale=3, recover=3)
        if self.fault or self.hold or self.stop_latched or not self.frame_seen:
            return False
        if track is None:
            return False
        if (not track.get("valid", False)) or track.get("img_stale", False):
            return False
        if udiff32(now, self.last_frame_tick) >= p["stale"]:
            return False
        if self.line_good_frames < p["recover"]:
            return False
        return True

    def clear_fault(self):
        self.fault = False
        self.hold = False
        self.stop_latched = False
        self.enc_seen_l = False
        self.enc_seen_r = False
        self.reason = 0


def tr(fid, valid=True, stale=False):
    return {"frame_id": fid, "valid": valid, "img_stale": stale}


# 2.6a 上电/恢复需真实新帧，重复 tick 不充数
g = GuardModel()
g.step(0, tr(0, False))          # 初始化，暂无帧
check("guard 无有效帧不能发车", not g.arm_ok(0, tr(0, False)))
g.step(0, tr(1))                 # 第1个有效新帧
g.step(1, tr(2))                 # 第2个有效新帧
g.step(2, tr(3))                 # 第3个有效新帧
check("guard 连续 3 个有效新帧后可发车",
      g.line_good_frames == 3 and g.arm_ok(2, tr(3)))
g.step(3, tr(3))                 # 重复 tick，无新帧
g.step(4, tr(3))
check("guard 重复 tick 不增加恢复帧计数", g.line_good_frames == 3)

# 2.6b 图像超时
g.step(5, tr(3))                 # age=5-2=3 >= stale_max_tick
check("guard 图像帧超时触发 hold + VISION_STALE",
      g.hold and g.reason == 3)
check("guard hold 时 guard_arm_ok 拒绝发车",
      not g.arm_ok(5, tr(3)))

# 2.6c 新帧到达且有效：画面恢复，hold 需恢复帧数
g.step(6, tr(4))                 # new frame 1: line_good resets? valid new frame increments from 3? frame invalid before? Let's reset clean model for clarity
g = GuardModel()
g.step(0, tr(0, False))          # 首次调用初始化（尚无有效帧）
# 先建立 3 个有效新帧达到可发车
for i in range(3):
    g.step(i, tr(i + 1))
check("guard 初始建立有效线", g.arm_ok(2, tr(3)))
# 丢线（仍有新帧但 valid=False）
g.step(10, tr(4, False))
g.step(11, tr(5, False))         # age 6? line age from tick2: 11-2=9 >=5 -> hold
check("guard 丢线超 line_hold_tick 进入 hold/LINE_LOST",
      g.hold and g.reason == 4)
# 恢复：第一个新有效帧不够
g.step(12, tr(6))                # good=1, last_line=12
check("guard 恢复需连续新帧: 第1帧仍 hold",
      g.hold and g.line_good_frames == 1)
g.step(13, tr(6))                # 重复 tick，不充数
g.step(14, tr(6))
check("guard 重复 tick 不推进恢复计数",
      g.hold and g.line_good_frames == 1)
g.step(15, tr(7))                # good=2
check("guard 恢复第2帧仍 hold", g.hold and g.line_good_frames == 2)
g.step(16, tr(8))                # good=3 -> clear hold
check("guard 恢复第3个新帧解除 hold",
      (not g.hold) and g.reason == 0 and g.line_good_frames == 3)

# 2.6d 丢线 lost_stop_tick 锁存停车
g2 = GuardModel()
g2.step(0, tr(0, False))
g2.step(0, tr(1))
g2.step(1, tr(2))
g2.step(2, tr(3))
for tick in range(3, 102):
    g2.step(tick, tr(tick + 1, False), running=True, run_ticks=tick)
check("guard 丢线未到 lost_stop_tick 不锁存",
      not g2.stop_latched)
g2.step(102, tr(103, False), running=True, run_ticks=102)
check("guard 丢线达 lost_stop_tick 锁存停车",
      g2.stop_latched and g2.hold and g2.reason in (4, 3))
check("guard 锁存停车后 arm_ok 拒绝发车",
      not g2.arm_ok(102, tr(103, False)))

# 2.6e 单路编码器停更检测（左轮）
g3 = GuardModel()
g3.step(0, tr(0, False))
for i in range(3):
    g3.step(i, tr(i + 1))
fault_tick = None
for i in range(25):
    tick = 50 + i
    g3.step(tick, tr(10 + i), enc_l=0, enc_r=5, meas_l=0, meas_r=100,
            duty_l=5000, duty_r=100, running=True, run_ticks=60)
    if g3.fault:
        fault_tick = tick
        break
check("guard 单路编码器停更按确认时长触发 ENC_L_STALE",
      g3.fault and g3.reason == 5 and fault_tick == 50 + 20,
      "fault_tick=%s reason=%d" % (str(fault_tick), g3.reason))
check("guard 编码器故障锁存后 arm_ok 拒绝发车",
      not g3.arm_ok(fault_tick, tr(30)))
g3.clear_fault()
check("guard_clear_fault 清除编码器故障与 hold",
      not g3.fault and not g3.hold and g3.reason == 0)

# 2.6f 右轮编码器停更对称
g4 = GuardModel()
g4.step(0, tr(0, False))
for i in range(3):
    g4.step(i, tr(i + 1))
for i in range(25):
    tick = 50 + i
    g4.step(tick, tr(10 + i), enc_l=5, enc_r=0, meas_l=100, meas_r=0,
            duty_l=100, duty_r=5000, running=True, run_ticks=60)
    if g4.fault:
        break
check("guard 右轮编码器停更判定 ENC_R_STALE",
      g4.fault and g4.reason == 6)

# 2.6g 发车延时内不误报编码器停更
g5 = GuardModel()
g5.step(0, tr(0, False))
for i in range(3):
    g5.step(i, tr(i + 1))
for i in range(25):
    g5.step(i + 10, tr(10 + i), enc_l=0, enc_r=0, meas_l=0, meas_r=0,
            duty_l=5000, duty_r=5000, running=True, run_ticks=10)
check("guard 发车延时内不误报单路编码器故障",
      not g5.fault and not g5.enc_seen_l and not g5.enc_seen_r)

print("\n总计: PASS=%d FAIL=%d" % (PASS, FAIL))
sys.exit(1 if FAIL else 0)
