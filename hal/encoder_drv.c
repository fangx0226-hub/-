/**
 * @file    encoder_drv.c
 * @brief   L1 编码器驱动实现（ENC_AB 正交 / ENC_DIR 方向+速度 双分支）
 * @layer   L1 hal
 *
 * 逐飞库对接：ENC_AB 分支用通用正交解码软件实现（A/B 双相采样，
 *   四倍频查表）；若实车选用逐飞库 QTIMER 硬件正交解码，则在
 *   TODO(LOCK) 处替换读出函数即可，接口契约不变。
 *   ENC_DIR 分支：A 相计数 + B 相电平判向（单相增量）。
 *
 * ISR/主循环分工：本驱动在 10ms 域由调度层调用 read_clear，
 *   ENC_AB 软件解码的 A/B 采样挂在定时器高频 tick（≥10kHz）或
 *   A 相外部中断中，仅查表累加计数（无阻塞/浮点/遍历）。
 */

#include "hal_drivers.h"

/* =====================================================================
 * 内部状态（计数为 10ms 周期增量，read_clear 读取并清零）
 * ===================================================================== */
static volatile int16 s_enc_l = 0;
static volatile int16 s_enc_r = 0;

#if (ENC_MODE == ENC_AB)
/* ---------------------------------------------------------------------
 * ENC_AB：正交解码四倍频查找表（A/B 相位差 90°）
 *   状态编码：高 2 位=A 相历史，低 2 位=A 相当前 | B 相，查表得增量
 *   表值：+1/-1/0（非法跳变如 00→11 计 0，抗干扰）
 * --------------------------------------------------------------------- */
static const CODE int8 s_qdec_table[16] = {
    0,  1, -1,  0,   /* 状态 0x0~0x3 */
    -1, 0,  0,  1,   /* 状态 0x4~0x7 */
    1,  0,  0, -1,   /* 状态 0x8~0xB */
    0, -1,  1,  0    /* 状态 0xC~0xF */
};

static uint8 s_ab_state_l = 0;    /* 左轮解码历史状态（低 2 位=上次 A|B） */
static uint8 s_ab_state_r = 0;    /* 右轮解码历史状态 */

/* 正交解码单步（高频 tick 或 A 相中断调用；仅查表累加，无重活） */
static void encoder_qdec_step_l(void)
{
    uint8 cur = 0;     /* 当前 A|B 电平（2 位） */

    /* 读左轮 A/B 相（逐飞库 gpio 读封装；实车引脚以 ENC_L_A/B 宏为准） */
    if ((ENC_L_A_PORT & (1u << ENC_L_A_BIT)) != 0) {
        cur |= 1u;
    }
    if ((ENC_L_B_PORT & (1u << ENC_L_B_BIT)) != 0) {
        cur |= 2u;
    }

    /* 状态推进：历史×4 + 当前 → 查表增量 */
    s_ab_state_l = (uint8)(((s_ab_state_l << 2) | cur) & 0x0Fu);
    s_enc_l = (int16)(s_enc_l + s_qdec_table[s_ab_state_l]);
}

static void encoder_qdec_step_r(void)
{
    uint8 cur = 0;

    if ((ENC_R_A_PORT & (1u << ENC_R_A_BIT)) != 0) {
        cur |= 1u;
    }
    if ((ENC_R_B_PORT & (1u << ENC_R_B_BIT)) != 0) {
        cur |= 2u;
    }

    s_ab_state_r = (uint8)(((s_ab_state_r << 2) | cur) & 0x0Fu);
    s_enc_r = (int16)(s_enc_r + s_qdec_table[s_ab_state_r]);
}

/* 高频采样入口（挂接定时器 tick ≥10kHz 或 A/B 外部中断；
 * 逐飞库中断通道 TODO(LOCK) 实车绑定） */
void encoder_sample_isr(void)
{
    encoder_qdec_step_l();
    encoder_qdec_step_r();
}

#elif (ENC_MODE == ENC_DIR)
/* ---------------------------------------------------------------------
 * ENC_DIR：A 相脉冲计数 + B 相电平判向（单相增量，1 倍频）
 * --------------------------------------------------------------------- */
void encoder_a_isr_l(void)   /* 左轮 A 相外部中断（边沿触发） */
{
    if ((ENC_L_B_PORT & (1u << ENC_L_B_BIT)) != 0) {
        s_enc_l = (int16)(s_enc_l + 1);
    } else {
        s_enc_l = (int16)(s_enc_l - 1);
    }
}

void encoder_a_isr_r(void)   /* 右轮 A 相外部中断（边沿触发） */
{
    if ((ENC_R_B_PORT & (1u << ENC_R_B_BIT)) != 0) {
        s_enc_r = (int16)(s_enc_r + 1);
    } else {
        s_enc_r = (int16)(s_enc_r - 1);
    }
}
#endif /* ENC_MODE */

/* =====================================================================
 * 接口实现
 * ===================================================================== */
void encoder_init(void)
{
    /* 编码器引脚输入模式初始化（逐飞库 gpio_init(dir=input)）：
     * ENC_AB → A/B 四线外部中断或高频采样；ENC_DIR → A 中断 + B 输入。
     * TODO(LOCK): P18/P19 连接器对应 MCU 引脚与中断通道实车绑定。 */
    s_enc_l = 0;
    s_enc_r = 0;
#if (ENC_MODE == ENC_AB)
    s_ab_state_l = 0;
    s_ab_state_r = 0;
#endif
}

void encoder_read_clear(int16 *enc_l, int16 *enc_r)
{
    /* 读取本 10ms 周期增量并清零（单字节读改写，关中断保护原子性；
     * 逐飞库中断开关 API 实车接入，此处语义注释化） */
    *enc_l = s_enc_l;
    *enc_r = s_enc_r;
    s_enc_l = 0;
    s_enc_r = 0;
}