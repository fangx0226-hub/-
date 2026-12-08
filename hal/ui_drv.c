/**
 * @file    ui_drv.c
 * @brief   L1 人机交互驱动实现（非阻塞蜂鸣状态机 + 按键消抖 + LED/拨码）
 * @layer   L1 hal
 *
 * 非阻塞设计（AGENTS 二-2/二-13 引申）：
 *   ui_10ms() 由调度层每 10ms 无条件调用一次，蜂鸣序列/按键消抖全部
 *   tick 计数推进，无任何阻塞延时。
 *
 * 蜂鸣时序为人机固定诊断节拍（非控制热路径参数），以文件级常量表达
 *   并注明；事件语义继承 GND22：过十字 1 声 / 过障碍 2 声 / 出环 3 声。
 *
 * 逐飞库对接：GPIO 读写（zf_driver_gpio）；LED/按键/拨码/蜂鸣器引脚
 *   TODO(LOCK) 实车锁定后进 hal_config.h 宏。
 */

#include "hal_drivers.h"

/* 蜂鸣时序（人机固定诊断节拍，非控制参数）：响 100ms / 停 100ms */
#define BEEP_ON_TICK    10u
#define BEEP_GAP_TICK   10u

/* 按键消抖：连续 3 个 10ms 采样一致才更新稳定键值（30ms 消抖窗） */
#define KEY_DEBOUNCE_N  3u

/* =====================================================================
 * 内部状态
 * ===================================================================== */
static uint8  s_beep_remain = 0;    /* 剩余鸣响次数 */
static uint16 s_beep_tick = 0;      /* 当前相位剩余 tick */
static uint8  s_beep_on = 0;        /* 1=蜂鸣器当前通电相位 */

static uint8  s_key_raw = 0;        /* 最近一次采样键值 */
static uint8  s_key_stable = 0;     /* 消抖后稳定键值 */
static uint8  s_key_same_cnt = 0;   /* 连续一致采样计数 */
static uint8  s_key_output = 0;     /* 待读取的一次性键值（读后清零） */

static uint8  s_led_mask = 0;       /* LED 状态位图缓存 */

/* =====================================================================
 * 内部：蜂鸣器/按键/拨码 GPIO 读写（逐飞库绑定点）
 * ===================================================================== */
static void buzzer_write(uint8 on)
{
    /* TODO(LOCK): 逐飞库 gpio 写（蜂鸣器引脚宏，实车锁定后进 hal_config） */
    (void)on;
}

static uint8 key_sample(void)
{
    /* TODO(LOCK): 逐飞库 gpio 读（按键引脚组，实车锁定后进 hal_config） */
    return 0;       /* 占位：无键 */
}

static void led_write(uint8 mask)
{
    /* TODO(LOCK): 逐飞库 gpio 写（LED 引脚组，实车锁定后进 hal_config） */
    (void)mask;
}

static uint8 switch_sample(void)
{
    /* TODO(LOCK): 逐飞库 gpio 读（8 位拨码引脚组，实车锁定后进 hal_config） */
    return 0;       /* 占位：全 0 档 */
}

/* =====================================================================
 * 接口实现
 * ===================================================================== */
void ui_init(void)
{
    s_beep_remain = 0;
    s_beep_tick = 0;
    s_beep_on = 0;
    buzzer_write(0);

    s_key_raw = 0;
    s_key_stable = 0;
    s_key_same_cnt = 0;
    s_key_output = 0;

    s_led_mask = 0;
    led_write(0);
}

void ui_10ms(void)
{
    uint8 k = 0;

    /* --- 蜂鸣序列状态机（非阻塞，tick 计数推进） --- */
    if (s_beep_tick > 0u) {
        s_beep_tick--;          /* 当前相位倒计时 */
    } else {
        if (s_beep_on != 0u) {
            /* 响相位结束 → 切停相位 */
            s_beep_on = 0;
            buzzer_write(0);
            s_beep_tick = BEEP_GAP_TICK;
            if (s_beep_remain > 0u) {
                s_beep_remain--;
            }
        } else if (s_beep_remain > 0u) {
            /* 停相位结束且还有剩余次数 → 切响相位 */
            s_beep_on = 1;
            buzzer_write(1);
            s_beep_tick = BEEP_ON_TICK;
        } else {
            /* 序列完成：保持静默（等待下一次 beep 请求） */
            s_beep_on = 0;
            buzzer_write(0);
            s_beep_tick = 0;
        }
    }

    /* --- 按键消抖（连续 KEY_DEBOUNCE_N 次一致采样才更新） --- */
    k = key_sample();
    if (k == s_key_raw) {
        if (s_key_same_cnt < KEY_DEBOUNCE_N) {
            s_key_same_cnt++;
        }
        if (s_key_same_cnt >= KEY_DEBOUNCE_N) {
            /* 稳定键值变化（含新按下沿）→ 输出一次性键值 */
            if (k != s_key_stable) {
                s_key_stable = k;
                if (k != 0u) {
                    s_key_output = k;   /* 仅按下沿置输出 */
                }
            }
        }
    } else {
        /* 采样变化 → 重置消抖窗 */
        s_key_raw = k;
        s_key_same_cnt = 0;
    }
}

void ui_buzzer_beep(uint8 times)
{
    /* 新请求到达：从响相位起步（清当前相位，立即发声） */
    s_beep_remain = times;
    s_beep_on = 1;
    buzzer_write(1);
    s_beep_tick = BEEP_ON_TICK;
}

void ui_led_set(uint8 mask)
{
    s_led_mask = mask;
    led_write(mask);
}

uint8 ui_switch_read(void)
{
    return switch_sample();
}

uint8 ui_key_read(void)
{
    uint8 k = s_key_output;
    s_key_output = 0;    /* 一次性键值：读后清零 */
    return k;
}