/**
 * @file    encoder_drv.c
 * @brief   L1 编码器驱动实现（逐飞 STC32G144K 硬件正交解码）
 * @layer   L1 hal
 *
 * 硬件绑定（已锁定，培训 3.4 / 2026-12-25 主板 H15/H16）：
 *   - 左轮：PWMC_ENCODER，A/B 相 = P4.0 / P4.2（H15：4=P4.0, 3=P4.2）
 *     （PWMC_ENCODER_CH1P_P40 / PWMC_ENCODER_CH2P_P42）
 *   - 右轮：PWMA_ENCODER，A/B 相 = P6.0 / P6.2（H16：4=P6.0, 3=P6.2）
 *     （PWMA_ENCODER_CH1P_P60 / PWMA_ENCODER_CH2P_P62）
 *   - 逐飞库正交读取已做四倍频右移两位（encoder_get_count 返回 /4 后计数），
 *     禁止再次除 4；右轮计数取反（培训 3.4 实测方向约定）。
 *
 * 接口：encoder_read_clear 在 10ms 域读取本周期增量并清零；
 *   不再使用软件 GPIO 查表/外部中断实现（旧骨架已删除）。
 */

#include "hal_drivers.h"
#include "zf_driver_encoder.h"

/* =====================================================================
 * 接口实现
 * ===================================================================== */
void encoder_init(void)
{
    /* 硬件正交解码初始化：PWMC=左轮(P40/P42)，PWMA=右轮(P60/P62) */
    encoder_quad_init(PWMC_ENCODER, PWMC_ENCODER_CH1P_P40, PWMC_ENCODER_CH2P_P42);
    encoder_quad_init(PWMA_ENCODER, PWMA_ENCODER_CH1P_P60, PWMA_ENCODER_CH2P_P62);
    encoder_clear_count(PWMC_ENCODER);
    encoder_clear_count(PWMA_ENCODER);
}

void encoder_read_clear(int16 *enc_l, int16 *enc_r)
{
    int16 l = 0;
    int16 r = 0;

    l = encoder_get_count(PWMC_ENCODER);
    r = encoder_get_count(PWMA_ENCODER);
    encoder_clear_count(PWMC_ENCODER);
    encoder_clear_count(PWMA_ENCODER);

#if (ENC_R_SIGN_INVERT != 0)
    r = (int16)(-r);
#endif

    if (enc_l != 0) {
        *enc_l = l;
    }
    if (enc_r != 0) {
        *enc_r = r;
    }
}
