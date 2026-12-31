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
 * 逐飞库对接：GPIO 读写（zf_driver_gpio）；KEY1=PB.2 / KEY2=PB.3 /
 *   KEY3=PB.4 / KEY4=P3.2、LED=P5.2、蜂鸣器=P6.5、拨码 SW1=PB.0/PB.1
 *   已按 2026-12-25 主板/核心板网表锁定于 hal_config.h。
 */

#include "hal_drivers.h"
#include "zf_driver_gpio.h"

/* 蜂鸣时序（人机固定诊断节拍，非控制参数）：响 100ms / 停 100ms */
#define BEEP_ON_TICK    10u
#define BEEP_GAP_TICK   10u

/* 按键消抖：连续 3 个 10ms 采样一致才更新稳定键值（30ms 消抖窗） */
#define KEY_DEBOUNCE_N  3u

/* 上电释放确认：所有键连续释放 5 个 10ms 采样后才允许首次按键事件 */
#define KEY_BOOT_RELEASE_TICKS  5u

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
static uint8  s_key_release_ticks = 0; /* 上电后连续释放计数 */
static uint8  s_boot_released = 0;  /* 1=上电释放确认完成，首次按键事件已允许 */

static uint8  s_led_mask = 0;       /* LED 状态位图缓存 */

/* =====================================================================
 * 内部：蜂鸣器/按键/LED/拨码 GPIO 读写（逐飞库绑定）
 *   引脚依据 hal_config.h 已锁定项 + 2026-12-25 主板/核心板网表
 * ===================================================================== */
static void buzzer_write(uint8 on)
{
    uint8 level = 0u;

    if (UI_BEEP_ACTIVE_HIGH != 0) {
        level = (uint8)((on != 0u) ? 1u : 0u);
    } else {
        level = (uint8)((on != 0u) ? 0u : 1u);
    }
    gpio_set_level(IO_P65, level);
}

static uint8 key_sample(void)
{
    uint8 pressed = 0u;

    /* KEY1~KEY4 均为低有效（外部上拉 3.3V，按下接地）：按下读到 0 */
    if (gpio_get_level(IO_PB2) == 0u) {
        pressed |= 0x01u;       /* bit0 = KEY1（PB.2，培训 3.1） */
    }
    if (gpio_get_level(IO_PB3) == 0u) {
        pressed |= 0x02u;       /* bit1 = KEY2（PB.3） */
    }
    if (gpio_get_level(IO_PB4) == 0u) {
        pressed |= 0x04u;       /* bit2 = KEY3（PB.4） */
    }
    if (gpio_get_level(IO_P32) == 0u) {
        pressed |= 0x08u;       /* bit3 = KEY4（P3.2） */
    }
    return pressed;
}

static void led_write(uint8 mask)
{
    uint8 on = 0u;

    if ((mask & 0x01u) != 0u) {
        on = 1u;
    }
    if (UI_LED_ACTIVE_LOW != 0) {
        gpio_set_level(IO_P52, (uint8)((on != 0u) ? 0u : 1u));
    } else {
        gpio_set_level(IO_P52, on);
    }
}

static uint8 switch_sample(void)
{
    uint8 mask = 0u;

    /* SW1 两位拨码（BSE02GR）：外部上拉 3.3V，合上接地读到 0；
     * 返回逻辑档位（1=合上），bit0=PB.0(SW1.1)，bit1=PB.1(SW1.2) */
    if (gpio_get_level(IO_PB0) == 0u) {
        mask |= 0x01u;
    }
    if (gpio_get_level(IO_PB1) == 0u) {
        mask |= 0x02u;
    }
    return mask;
}

/* =====================================================================
 * 接口实现
 * ===================================================================== */
void ui_init(void)
{
    /* GPIO 初始化：KEY1~KEY4/拨码 SW1 上拉输入；LED=P5.2 推挽输出；
     * 蜂鸣器=P6.5 推挽输出初始静默 */
    gpio_init(IO_PB2, GPI, 1u, GPI_PULL_UP);
    gpio_init(IO_PB3, GPI, 1u, GPI_PULL_UP);
    gpio_init(IO_PB4, GPI, 1u, GPI_PULL_UP);
    gpio_init(IO_P32, GPI, 1u, GPI_PULL_UP);
    gpio_init(IO_PB0, GPI, 1u, GPI_PULL_UP);
    gpio_init(IO_PB1, GPI, 1u, GPI_PULL_UP);
    gpio_init(IO_P52, GPO, 1u, GPO_PUSH_PULL);
    gpio_init(IO_P65, GPO, 0u, GPO_PUSH_PULL);

    s_beep_remain = 0;
    s_beep_tick = 0;
    s_beep_on = 0;
    buzzer_write(0);

    s_key_raw = 0;
    s_key_stable = 0;
    s_key_same_cnt = 0;
    s_key_output = 0;
    s_key_release_ticks = 0;
    s_boot_released = 0;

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

    /* --- 上电按键释放锁存：所有键连续释放 >=5 tick 后才允许首次按键事件 --- */
    k = key_sample();
    if (s_boot_released == 0u) {
        if (k == 0u) {
            if (s_key_release_ticks < KEY_BOOT_RELEASE_TICKS) {
                s_key_release_ticks++;
            }
            if (s_key_release_ticks >= KEY_BOOT_RELEASE_TICKS) {
                s_boot_released = 1u;
                s_key_raw = 0u;
                s_key_stable = 0u;
                s_key_same_cnt = KEY_DEBOUNCE_N;
                s_key_output = 0u;
            }
        } else {
            s_key_release_ticks = 0u;
            s_key_raw = k;
            s_key_stable = 0u;
            s_key_same_cnt = 0u;
            s_key_output = 0u;
        }
        return;
    }

    /* --- 按键消抖（连续 KEY_DEBOUNCE_N 次一致采样才更新） --- */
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

uint8 ui_boot_key_released(void)
{
    return s_boot_released;
}