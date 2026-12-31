/**
 * @file    flash_param.c
 * @brief   L1 STC32G IAP 参数持久化实现（CRC16 校验 + IAP 安全锁拦截）
 * @layer   L1 hal
 *
 * 安全锁（AGENTS 一-12，Phase 1 Review 修订项 2 放宽）：
 *   前置校验 state != CAR_RUNNING 且 motor_pwm_all_zero()==1；
 *   允许开机 CAR_IDLE 加载、CAR_CONFIG/CAR_STOPPED 保存；
 *   不满足立即返回 FLASH_PARAM_ERR_NOT_STOPPED 拒绝执行，
 *   禁止静默延后重试。
 *
 * CRC16：CRC-16/CCITT（多项式 0x1021，初值 0xFFFF），逐位运算无查表
 *   （节省 ROM 512B 表；参数区 ~600B × 8bit ≈ 4800 次移位，IAP 前一次性
 *   开销可接受）。CRC 覆盖 Param_t 头部至 crc16 字段之前的全部字节。
 *
 * 逐飞库对接：STC32G IAP 经逐飞库 zf_driver_eeprom API
 *   （iap_init / iap_read_byte / iap_write_byte / iap_erase_page / iap_idle）。
 */

#include "hal_drivers.h"
#include "zf_driver_eeprom.h"
#include <stddef.h>    /* offsetof（C89 标准，消除手算偏移） */

/* IAP 参数区地址/页大小定义于 hal_config.h：
 * FLASH_PARAM_SECTOR_ADDR / FLASH_PARAM_SECTOR_SIZE = 512B 页 */

/* =====================================================================
 * 内部：IAP 底层绑定（逐飞库 zf_driver_eeprom）：
 *   iap_init() 使能 IAP + 设置等待时间；iap_idle() 操作后失能
 *   （安全锁前置校验仍由 flash_guard_check 强制，跑车期间不会进入本层）
 * ===================================================================== */
static uint8 flash_read_byte(uint32 addr)
{
    uint8 dat = 0;

    iap_init();
    dat = iap_read_byte(addr);
    iap_idle();
    return dat;
}

static uint8 flash_write_bytes(uint32 addr, const uint8 *buf, uint16 len)
{
    uint16 i = 0;
    uint32 addr_i = addr;

    if (buf == 0) {
        return FLASH_PARAM_ERR_PROG;
    }
    iap_init();
    for (i = 0; i < len; i++) {
        iap_write_byte(addr_i, buf[i]);
        addr_i++;
    }
    iap_idle();
    return FLASH_PARAM_OK;
}

static uint8 flash_erase_sector(uint32 addr)
{
    iap_init();
    iap_erase_page(addr);
    iap_idle();
    return FLASH_PARAM_OK;
}

/* =====================================================================
 * CRC-16/CCITT（0x1021，初值 0xFFFF，逐位运算）
 *   len 为字节数；覆盖 Param_t 除末尾 crc16 字段外的全部字节
 * ===================================================================== */
static uint16 flash_crc16(const uint8 *data, uint16 len)
{
    uint16 crc = 0xFFFFu;
    uint16 i = 0;
    uint8  bit = 0;

    for (i = 0; i < len; i++) {
        crc ^= (uint16)((uint16)data[i] << 8);
        for (bit = 0; bit < 8u; bit++) {
            if ((crc & 0x8000u) != 0u) {
                crc = (uint16)((uint16)(crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16)(crc << 1);
            }
        }
    }
    return crc;
}

/* =====================================================================
 * 前置安全校验（save/load 共用）
 *   返回 1=通过（非运行态且双轮 PWM=0）；0=拒绝
 * ===================================================================== */
static uint8 flash_guard_check(CarState_e state)
{
    if (state == CAR_RUNNING) {
        return 0;       /* 运行态：跑车期间严禁 Flash 操作 */
    }
    if (motor_pwm_all_zero() == 0u) {
        return 0;       /* 电机仍有输出：拒绝（IAP 擦写期间电机失控风险） */
    }
    return 1;
}

/* =====================================================================
 * 接口实现
 * ===================================================================== */
uint8 flash_param_save(CarState_e state)
{
    uint8  ret = 0;
    uint16 crc = 0;
    uint16 body_len = 0;

    /* ① 前置拦截（不满足立即拒绝，禁止静默延后重试） */
    if (flash_guard_check(state) == 0) {
        return FLASH_PARAM_ERR_NOT_STOPPED;
    }

    /* ② 参数长度（offsetof 定位 crc16 字段，CRC 覆盖其前全部字节） */
    body_len = (uint16)offsetof(Param_t, crc16);

    /* ③ 计算并回填 CRC（g_param 为 XDATA，按字节指针访问） */
    g_param.param_ver = PARAM_VERSION;
    g_param.param_size = (uint16)sizeof(Param_t);
    g_param.magic = PARAM_MAGIC;
    crc = flash_crc16((const uint8 *)&g_param, body_len);
    g_param.crc16 = crc;

    /* ④ 擦扇区 + 整体写入 */
    ret = flash_erase_sector(FLASH_PARAM_SECTOR_ADDR);
    if (ret != FLASH_PARAM_OK) {
        return FLASH_PARAM_ERR_PROG;
    }
    ret = flash_write_bytes(FLASH_PARAM_SECTOR_ADDR,
                            (const uint8 *)&g_param,
                            (uint16)sizeof(Param_t));
    if (ret != FLASH_PARAM_OK) {
        return FLASH_PARAM_ERR_PROG;
    }
    return FLASH_PARAM_OK;
}

uint8 flash_param_load(CarState_e state)
{
    uint16 body_len = 0;
    uint16 magic = 0;
    uint16 crc_flash = 0;
    uint16 crc_calc = 0;
    uint8  byte_lo = 0;
    uint8  byte_hi = 0;
    const uint8 *p = 0;
    uint16 i = 0;

    /* ① 前置拦截（开机 CAR_IDLE 加载合法；运行态拒绝） */
    if (flash_guard_check(state) == 0) {
        return FLASH_PARAM_ERR_NOT_STOPPED;
    }

    /* ② 参数长度与字段偏移（offsetof 消除手算偏移与 padding 依赖）：
     *    CRC 覆盖 crc16 字段之前的全部字节 */
    body_len = (uint16)offsetof(Param_t, crc16);

    /* magic 字段读取（紧邻 crc16 之前 2 字节，offsetof 定位） */
    byte_lo = flash_read_byte(FLASH_PARAM_SECTOR_ADDR + (uint32)offsetof(Param_t, magic));
    byte_hi = flash_read_byte(FLASH_PARAM_SECTOR_ADDR + (uint32)(offsetof(Param_t, magic) + 1u));
    magic = (uint16)((uint16)byte_hi << 8 | byte_lo);
    if (magic != PARAM_MAGIC) {
        return FLASH_PARAM_ERR_CRC;     /* 空片/错版参数区 */
    }

    /* 版本/尺寸校验：布局不一致立即拒绝，由调用方回退默认参数 */
    byte_lo = flash_read_byte(FLASH_PARAM_SECTOR_ADDR + (uint32)offsetof(Param_t, param_ver));
    byte_hi = flash_read_byte(FLASH_PARAM_SECTOR_ADDR + (uint32)(offsetof(Param_t, param_ver) + 1u));
    if ((uint16)((uint16)byte_hi << 8 | byte_lo) != PARAM_VERSION) {
        return FLASH_PARAM_ERR_CRC;
    }
    byte_lo = flash_read_byte(FLASH_PARAM_SECTOR_ADDR + (uint32)offsetof(Param_t, param_size));
    byte_hi = flash_read_byte(FLASH_PARAM_SECTOR_ADDR + (uint32)(offsetof(Param_t, param_size) + 1u));
    if ((uint16)((uint16)byte_hi << 8 | byte_lo) != (uint16)sizeof(Param_t)) {
        return FLASH_PARAM_ERR_CRC;
    }

    /* crc 字段读取（末尾 2 字节） */
    byte_lo = flash_read_byte(FLASH_PARAM_SECTOR_ADDR + (uint32)body_len);
    byte_hi = flash_read_byte(FLASH_PARAM_SECTOR_ADDR + (uint32)(body_len + 1u));
    crc_flash = (uint16)((uint16)byte_hi << 8 | byte_lo);

    /* ③ 逐字节读入 g_param 并重算 CRC 比对（主机占位路径：flash_read_byte
     *    返回空片 0xFF → CRC 必然失配 → 调用方回退默认参数） */
    p = (const uint8 *)&g_param;        /* 借道 g_param 作读缓冲 */
    for (i = 0; i < (uint16)sizeof(Param_t); i++) {
        ((uint8 *)p)[i] = flash_read_byte(FLASH_PARAM_SECTOR_ADDR + (uint32)i);
    }
    crc_calc = flash_crc16(p, body_len);
    if (crc_calc != crc_flash) {
        return FLASH_PARAM_ERR_CRC;
    }

    return FLASH_PARAM_OK;
}