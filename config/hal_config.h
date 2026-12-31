/**
 * @file    hal_config.h
 * @brief   硬件引脚映射与编译开关（config 层；引脚宏仅 L1 hal 使用，
 *          TEST_MODE_*/DBG_LOG_EN 等编译开关供各层条件编译读取）
 * @layer   config
 *
 * 依据：
 *   - 《四轮摄像头+驱动》EasyEDA 工程（2026-12-25）：STC32G144 主板、
 *     STC32G144 核心板、DRV8701 双驱驱动板 PCB 网表
 *   - 《PCB_PCB1_2026-12-16 / 核心板 2026-12-20 / 驱动 2026-12-16》PDF
 *   - 《STC32G144K246主板V1.0原理图》(V1.0.3.0, 2026-01-05) 历史核对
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
 * 一-b、黑匣子日志编译开关（P1）：
 *   DBG_LOG_EN=0：全部日志调用编译为空（不含环缓冲/记录函数）；
 *   LOG_RING_N：36B 样本环深度，默认 256（≈2.56s@10ms），RAM 紧张可改 128；
 *   LOG_EVENT_N：8B 事件环深度（2 的幂，默认 32）。
 *   支持 Keil 预处理器 -D 覆盖（量产关闭日志可在工程选项定义 DBG_LOG_EN=0）。 */
#ifndef DBG_LOG_EN
#define DBG_LOG_EN      1u
#endif
#ifndef LOG_RING_N
#define LOG_RING_N      256u
#endif
#ifndef LOG_EVENT_N
#define LOG_EVENT_N     32u
#endif

/* 编译期测试模式（P1，见 app/test_modes.c）：
 *   非动力模式（CAMERA/OBSERVE/ENCODER/SERVO）在编译期彻底移除电机解锁
 *   与 motor_set 调用路径；BENCH/TRACK_LOW/RUN 才允许动力输出。
 *   默认选取最安全的 CAMERA（板子未焊/未台架前禁止默认带动力）。 */
#define TEST_MODE_NONE      0
#define TEST_MODE_CAMERA    1   /* 仅相机 + 二值化 + 帧率/阈值自检，无动力 */
#define TEST_MODE_OBSERVE   2   /* 完整感知/决策观察，出口强制零 */
#define TEST_MODE_ENCODER   3   /* 手推/手转编码器自检与脉冲/厘米标定 */
#define TEST_MODE_SERVO     4   /* 仅舵机扫掠，双电机锁零 */
#define TEST_MODE_BENCH     5   /* 架空双电机方向/阶跃/PI 测试 */
#define TEST_MODE_TRACK_LOW 6   /* 完整巡线，低速上限 */
#define TEST_MODE_RUN       7   /* 正常比赛 */

#ifndef TEST_MODE
#define TEST_MODE           TEST_MODE_CAMERA
#endif

#if (TEST_MODE < TEST_MODE_CAMERA) || (TEST_MODE > TEST_MODE_RUN)
#error "TEST_MODE invalid"
#endif

#if (TEST_MODE == TEST_MODE_BENCH) \
    || (TEST_MODE == TEST_MODE_TRACK_LOW) \
    || (TEST_MODE == TEST_MODE_RUN)
#define TEST_MODE_POWERED   1
#else
#define TEST_MODE_POWERED   0
#endif

/* =====================================================================
 * 二、AL422B(U8) FIFO 帧缓存引脚（主板，与逐飞库 FIFO_*_PIN 一致）
 *   采集链路：场中断(VSY) → 锁存整帧 → 逐行读出 → 同步二值化
 *   写入 2.88KB 位图（188x120）。
 *   2026-12-25 主板网表核对：
 *     J1(2x8) 摄像头接口：1=VCCCAM, 2..16 交替 DI7..DI0/GND/VSY/HREF/
 *       IIC/PCLK；VSY 网络名为 "3.3"（J1.5 → U1.16/P3.3）。
 *     U2 AL422B：DI0~DI7=J1 数据线，DO0~DO7=P2.0~P2.7，
 *       WCK=PCLK(摄像头像素时钟)，WRST=P7.3，RCK=P3.7，
 *       RRST=P4.3，OE=P7.2，WE=U3 NAND(P4.1, HREF)。
 *     U3 SN74LVC1G00：A=P4.1，B=HREF，Y=WE → P4.1 为写使能门控。
 * ===================================================================== */
#define CAM_DATA_PORT_NAME  "P2"    /* D0~D7 = P2.0~P2.7，8 位数据口 */
#define CAM_DATA_PORT       P2
#define CAM_DATA_BIT_LO     0       /* D0 → P2.0 */
#define CAM_DATA_BIT_HI     7       /* D7 → P2.7 */

#define CAM_VSY_PORT_NAME   "P3.3"  /* 场同步信号（INT1_P33，最高优先级中断源） */
#define CAM_VSY_PORT        P3
#define CAM_VSY_BIT         3

#define CAM_WEN_PORT_NAME   "P4.1"  /* FIFO 写使能门控（与 HREF 经 U3 NAND 合成 WE） */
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
 *   驱动板 P1(2x3) 经 SN74HC125 缓冲后接 DRV8701E：
 *     P1.1=PH_L_IN, P1.2=PH_R_IN, P1.3/4=GND,
 *     P1.5=EN_L_IN, P1.6=EN_R_IN；
 *   nSLEEP 由驱动板物理开关 SW1 控制（接 3.3V LDO），MCU 无权操作
 *   （AGENTS 一-13）。
 *   主板 H19(2x3) 主用电机口（与 P1 一一对应）：
 *     H19.1=P7.6 → PH_L（左 DIR），H19.2=P7.4 → PH_R（右 DIR），
 *     H19.5=P7.7 → EN_L（左 PWM），H19.6=P7.5 → EN_R（右 PWM）。
 *   主板 H20(2x3) 备用电机口：
 *     H20.1=P5.2 → PH_L，H20.2=P5.0 → PH_R，
 *     H20.5=P5.3 → EN_L，H20.6=P5.1 → EN_R。
 *     注意 P5.2 同时接核心板 LED2，使用 H20 时 LED 支路会影响方向脚。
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
 *   2026-12-25 主板舵机排针：H14=PA.0（主用）, H13=PA.2,
 *     H12=PA.4, H11=PA.6；H17=PA.1, H18=PA.3（备用通道）。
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
 *   2026-12-25 主板排针：H15 左编码器（4=P4.0, 3=P4.2, 5=3V3, 6=GND），
 *     H16 右编码器（4=P6.0, 3=P6.2, 5=3V3, 6=GND）。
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
 *   2026-12-25 主板 U13 为 1x8 模块插座：
 *     1=3V3, 2=GND, 3=P8.7(SCLK), 4=P8.5(MOSI), 5=P8.6(MISO), 6=P3.4(CS)。
 * ===================================================================== */
#define IMU_MODEL_NAME      "IMU660RA"
#define IMU_SPI_SCLK_NAME   "P8.7"
#define IMU_SPI_MOSI_NAME   "P8.5"
#define IMU_SPI_MISO_NAME   "P8.6"
#define IMU_SPI_CS_NAME     "P3.4"

/* =====================================================================
 * 七、人机交互引脚（2026-12-25 主板 + 核心板网表核对）
 *   按键均为低有效（外部上拉 3.3V，按下接地）：
 *     KEY1=PB.2（主板 SW2，培训 3.1），KEY2=PB.3（SW3），
 *     KEY3=PB.4（SW4），KEY4=P3.2（主板 SW5 / 核心板 SW2）。
 *   拨码开关 SW1（BSE02GR，2 位，低有效）：
 *     bit0=PB.0（SW1.1），bit1=PB.1（SW1.2），外部上拉 3.3V。
 *   LED：核心板 LED2 阳极经 R9 接 3.3V、阴极接 P5.2 → 低电平点亮。
 *   蜂鸣器：P6.5 经 R17 驱动 NPN Q1，蜂鸣器由 3.3V 供电 → 高电平鸣响。
 * ===================================================================== */
#define UI_KEY1_NAME        "PB.2"  /* KEY1，低有效按下（培训 3.1） */
#define UI_KEY2_NAME        "PB.3"  /* KEY2，低有效按下 */
#define UI_KEY3_NAME        "PB.4"  /* KEY3，低有效按下 */
#define UI_KEY4_NAME        "P3.2"  /* KEY4，低有效按下（主板 SW5/核心板 SW2） */
#define UI_SW1_NAME         "PB.0"  /* 拨码 SW1.1（bit0），低有效 */
#define UI_SW2_NAME         "PB.1"  /* 拨码 SW1.2（bit1），低有效 */
#define UI_LED_NAME         "P5.2"  /* 核心板可控 LED2（培训 2.5） */
#define UI_LED_ACTIVE_LOW   1       /* LED 低电平点亮（核心板 LED2 阳极接 3.3V） */
#define UI_BEEP_NAME        "P6.5"  /* 蜂鸣器（NPN Q1 驱动，3.3V 供电） */
#define UI_BEEP_ACTIVE_HIGH 1       /* 蜂鸣器高电平鸣响（NPN 导通） */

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
