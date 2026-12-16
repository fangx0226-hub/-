/**
 * @file    hal_config.h
 * @brief   硬件引脚映射与选型开关（唯一硬件配置入口，L1 hal 专属消费）
 * @layer   config
 *
 * 依据：
 *   - 《STC32G144K246主板V1.0原理图》(V1.0.3.0, 2026-01-05)
 *   - 《DRV8701E_V1.3原理图》
 *   - 逐飞 STC32G144K 开源库 V3.2.1 与培训样例（ch03 3.1/3.3/3.4/3.5/3.6/3.7）
 * 约定：本文件只做宏定义（引脚/通道文本替换），不引用寄存器实体；
 *       具体寄存器/逐飞库调用统一由 hal/*.c 绑定。
 * 未锁定项：一律 TODO(LOCK) 标注。
 */

#ifndef HAL_CONFIG_H
#define HAL_CONFIG_H

/* =====================================================================
 * 一、选型开关（硬件型号解耦）
 * ===================================================================== */

/* 摄像头型号（已确定）：逐飞科技 总钻风 MT9V034（MT9V03X 灰度全局快门，
 * 原生 188x120，逐飞 STC32G144K 开源库 zf_device_mt9v03x 驱动）。
 * 配置接口为 IIC（SCL=PB.6 / SDA=PB.7，频率建议 <50kHz）；
 * 主板侧经 AL422B(U8) FIFO 8 位数据口读出后写入位图（2.88KB/帧）。 */
#define CAM_SEEKFREE_MT9V034 1  /* 逐飞 总钻风 MT9V034 灰度（已锁定） */
#define CAM_MT9V034     1       /* 兼容别名：灰度摄像头 */
#define CAM_OV7725      2       /* 保留：硬件二值化摄像头（未选用） */
#define CAM_TYPE        CAM_SEEKFREE_MT9V034

/* 编码器制式：ENC_AB=正交解码（已锁定：PWMC 左轮 / PWMA 右轮） */
#define ENC_DIR         1
#define ENC_AB          2
#define ENC_MODE        ENC_AB
#define ENC_R_SIGN_INVERT 1     /* 右轮计数取反（培训 3.4：向前手转两轮累计增加） */

/* 调试功能编译开关（AGENTS 二-13：量产编译为空，禁止量产阻塞） */
#define DBG_UART_IMG_EN 0       /* 串口传图（1.7s/帧级阻塞，仅调试编译允许） */
#define DBG_OLED_EN     0       /* OLED 显示/刷屏 */

/* =====================================================================
 * 二、AL422B(U8) FIFO 帧缓存引脚（主板，与逐飞库 FIFO_*_PIN 一致）
 *   采集链路：场中断(VSY) → 锁存整帧 → 逐行读出 → 同步二值化
 *   写入 2.88KB 位图（188x120）。
 * ===================================================================== */
#define CAM_DATA_PORT_NAME  "P2"    /* D0~D7 = P2.0~P2.7，8 位数据口 */
#define CAM_DATA_PORT       P2
#define CAM_DATA_BIT_LO     0       /* D0 → P2.0 */
#define CAM_DATA_BIT_HI     7       /* D7 → P2.7 */

#define CAM_VSY_PORT_NAME   "P3.3"  /* 场同步信号（INT1_P33，最高优先级中断源） */
#define CAM_VSY_PORT        P3
#define CAM_VSY_BIT         3

#define CAM_WEN_PORT_NAME   "P4.1"  /* FIFO 写使能（逐飞库 FIFO_WE_PIN = IO_P41） */
#define CAM_WEN_PORT        P4
#define CAM_WEN_BIT         1

#define CAM_WRST_PORT_NAME  "P7.3"  /* FIFO 写指针复位（逐飞库 IO_P73） */
#define CAM_WRST_PORT       P7
#define CAM_WRST_BIT        3

#define CAM_RCK_PORT_NAME   "P3.7"  /* FIFO 读时钟（逐飞库 IO_P37） */
#define CAM_RCK_PORT        P3
#define CAM_RCK_BIT         7

#define CAM_RRST_PORT_NAME  "P4.3"  /* FIFO 读指针复位（逐飞库 IO_P43） */
#define CAM_RRST_PORT       P4
#define CAM_RRST_BIT        3

#define CAM_OE_PORT_NAME    "P7.2"  /* FIFO 输出使能，低有效（逐飞库 IO_P72） */
#define CAM_OE_PORT         P7
#define CAM_OE_BIT          2

/* 摄像头配置接口（逐飞 总钻风 MT9V034 仅支持 IIC）：PB.6/PB.7 */
#define CAM_CFG_SCL_PORT_NAME   "PB.6"  /* IIC-SCL（逐飞库 IO_PB6） */
#define CAM_CFG_SDA_PORT_NAME   "PB.7"  /* IIC-SDA（逐飞库 IO_PB7） */
#define CAM_CFG_IIC_DELAY_US    50u     /* 总钻风 IIC 延时（逐飞库 MT9V03X_COF_IIC_DELAY） */

/* =====================================================================
 * 三、DRV8701E 双电机驱动引脚（EN=PWM 占空比，PH=DIR 方向，已锁定）
 *   驱动板 P4 口仅引出 EN_1/PH_1/EN_2/PH_2 + GND；
 *   nSLEEP 由板载物理开关 S1 控制，MCU 无权操作（AGENTS 一-13）。
 *   培训 3.3 核实：左轮 DIR=P7.6 / PWM=P7.7，右轮 DIR=P7.4 / PWM=P7.5。
 *   PWMB 组：PWMB_CH4_P77（左轮 EN_1）、PWMB_CH2_P75（右轮 EN_2）。
 * ===================================================================== */
#define MOTOR_L_EN_PORT     P7      /* 左轮 EN_1（PWM） */
#define MOTOR_L_EN_BIT      7       /* P7.7 → PWMB_CH4_P77 */
#define MOTOR_L_PH_PORT     P7      /* 左轮 PH_1（DIR） */
#define MOTOR_L_PH_BIT      6       /* P7.6 → IO_P76 */

#define MOTOR_R_EN_PORT     P7      /* 右轮 EN_2（PWM） */
#define MOTOR_R_EN_BIT      5       /* P7.5 → PWMB_CH2_P75 */
#define MOTOR_R_PH_PORT     P7      /* 右轮 PH_2（DIR） */
#define MOTOR_R_PH_BIT      4       /* P7.4 → IO_P74 */

#define MOTOR_PWM_FREQ_HZ   10000u  /* 驱动 PWM 频率（培训 3.3） */
#define MOTOR_PWM_DUTY_MAX  10000u  /* 逐飞库 PWM_DUTY_MAX */

/* =====================================================================
 * 四、舵机接口（硬件 PWM 输出，无软件 PWM，已锁定）
 *   培训 3.5 核实：PA.0 = PWME_CH1P_PA0，50Hz，中位 750/10000 = 1.5ms。
 * ===================================================================== */
#define SERVO_PIN_SEL       SERVO_PIN_P13_PA0
#define SERVO_PIN_P13_PA0   0       /* 默认：PA.0 → PWME_CH1P_PA0 */
#define SERVO_PWM_FREQ_HZ   50u     /* 舵机 50Hz */
#define SERVO_PERIOD_US     20000u  /* 20ms */

/* =====================================================================
 * 五、编码器接口（已锁定：硬件正交解码）
 *   培训 3.4 核实：
 *     左轮 → PWMC_ENCODER，A/B 相 P4.0 / P4.2（PWMC_ENCODER_CH1P_P40 / CH2P_P42）
 *     右轮 → PWMA_ENCODER，A/B 相 P6.0 / P6.2（PWMA_ENCODER_CH1P_P60 / CH2P_P62）
 *   库读取已做四倍频右移两位，禁止再次除 4。
 * ===================================================================== */
#define ENC_L_A_PORT_NAME   "P4.0"
#define ENC_L_B_PORT_NAME   "P4.2"
#define ENC_R_A_PORT_NAME   "P6.0"
#define ENC_R_B_PORT_NAME   "P6.2"

/* =====================================================================
 * 六、姿态传感器（已锁定：IMU660RA，硬件 SPI3）
 *   逐飞库 zf_device_imu660ra.h 默认硬件 SPI：
 *   SCLK=P8.7, MOSI=P8.5, MISO=P8.6, CS=P3.4，SPI_3。
 * ===================================================================== */
#define IMU_MODEL_NAME      "IMU660RA"
#define IMU_SPI_SCLK_NAME   "P8.7"
#define IMU_SPI_MOSI_NAME   "P8.5"
#define IMU_SPI_MISO_NAME   "P8.6"
#define IMU_SPI_CS_NAME     "P3.4"

/* =====================================================================
 * 七、人机交互引脚（原理图 V1.0.3.0 + 培训样例）
 * ===================================================================== */
#define UI_KEY1_NAME        "PB.2"  /* KEY1，低有效按下（培训 3.1） */
#define UI_LED_NAME         "P5.2"  /* 板载可控 LED（培训 2.5） */
#define UI_LED_ACTIVE_LOW   1       /* LED 低电平点亮（实车复核） */
#define UI_BEEP_NAME        "P6.5"  /* 蜂鸣器（原理图：蜂鸣器 IO 6.5，NPN 驱动） */
#define UI_BEEP_ACTIVE_HIGH 1       /* 蜂鸣器高电平鸣响（实车复核） */
/* TODO(LOCK): 拨码开关具体引脚分配（原理图 B.0~B.4 复用区，待台架核对） */

/* =====================================================================
 * 八、系统时钟、10ms tick 与参数存储
 * ===================================================================== */
#define SYS_CLOCK_NAME      "SYSTEM_CLOCK_96M" /* 逐飞库 clock_init(96MHz) */
#define SYS_TICK_MS         10      /* 控制环固定节拍（AGENTS 一-14） */
#define SYS_TICK_PIT_NAME   "TIM1_PIT" /* 10ms 系统 tick：PIT TIM1（培训样例同款） */

/* STC32G EEPROM/IAP 参数区：页 0（iap_erase_page 按 512B 页擦除；
 * Param_t ≈ 411B 单页可容纳，避开程序区）。 */
#define FLASH_PARAM_SECTOR_ADDR   0x0000u
#define FLASH_PARAM_SECTOR_SIZE   512u
/* TODO(LOCK): 最终链接脚本/EEPROM 分区核对后确认参数页地址 */

#endif /* HAL_CONFIG_H */
