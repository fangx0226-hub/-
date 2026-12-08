/**
 * @file    hal_config.h
 * @brief   硬件引脚映射与选型开关（唯一硬件配置入口，L1 hal 专属消费）
 * @layer   config
 *
 * 依据：《STC32G144K246主板V1.0原理图》《DRV8701E_V1.3原理图》（总架构师 2026-12-08 复核版）
 * 约定：本文件只做宏定义（端口名/位号文本替换），不引用寄存器实体，
 *       具体寄存器访问统一由 hal/*.c 绑定，保证头文件在主机测试环境可编译。
 * 未锁定项：一律 TODO(LOCK) 标注，锁定后由总架构师复核修订。
 */

#ifndef HAL_CONFIG_H
#define HAL_CONFIG_H

/* =====================================================================
 * 一、选型开关（硬件型号解耦）
 * ===================================================================== */

/* 摄像头型号：主板自带 AL422B(U8) 帧缓存，两类均为 FIFO 读出方式，
 * 差异仅在配置串口初始化与二值化策略（vision 层按宏分支） */
#define CAM_MT9V034     1       /* 灰度摄像头（默认） */
#define CAM_OV7725      2       /* 硬件二值化摄像头 */
#define CAM_TYPE        CAM_MT9V034

/* 编码器制式：ENC_AB=正交解码（默认，主板 8.x/9.x），ENC_DIR=方向+速度 */
#define ENC_DIR         1
#define ENC_AB          2
#define ENC_MODE        ENC_AB

/* 调试功能编译开关（AGENTS 二-13：量产编译为空，禁止量产阻塞） */
#define DBG_UART_IMG_EN 0       /* 串口传图（1.7s/帧级阻塞，仅调试编译允许） */
#define DBG_OLED_EN     0       /* OLED 显示/刷屏 */

/* =====================================================================
 * 二、AL422B(U8) FIFO 帧缓存引脚（主板）
 *   采集链路（AGENTS 接口约定）：
 *   场中断(VSY) → 锁存整帧（WEN 时窗 + WRST 复位写指针）
 *   → 主循环按需读出（RRST 复位读指针 + RCK 逐字节 + OE 使能）
 *   → 同步二值化写入 2.4KB 位图；禁止 MCU RAM 驻留原始灰度全幅。
 * ===================================================================== */
#define CAM_DATA_PORT_NAME  "P2"    /* D0~D7 = P2.0~P2.7，8 位数据口 */
#define CAM_DATA_PORT       P2
#define CAM_DATA_BIT_LO     0       /* D0 → P2.0 */
#define CAM_DATA_BIT_HI     7       /* D7 → P2.7 */

#define CAM_VSY_PORT_NAME   "P3.3"  /* 场同步信号（最高优先级中断源） */
#define CAM_VSY_PORT        P3
#define CAM_VSY_BIT         3

#define CAM_WEN_PORT_NAME   "P4.1"  /* FIFO 写使能 */
#define CAM_WEN_PORT        P4
#define CAM_WEN_BIT         1

#define CAM_WRST_PORT_NAME  "P7.3"  /* FIFO 写指针复位 */
#define CAM_WRST_PORT       P7
#define CAM_WRST_BIT        3

#define CAM_RCK_PORT_NAME   "P3.7"  /* FIFO 读时钟 */
#define CAM_RCK_PORT        P3
#define CAM_RCK_BIT         7

#define CAM_RRST_PORT_NAME  "P4.3"  /* FIFO 读指针复位 */
#define CAM_RRST_PORT       P4
#define CAM_RRST_BIT        3

#define CAM_OE_PORT_NAME    "P7.2"  /* FIFO 输出使能（低有效） */
#define CAM_OE_PORT         P7
#define CAM_OE_BIT          2

/* 摄像头配置串口（MT9V034/OV7725 寄存器配置）：PB.6/PB.7 */
#define CAM_UART_PORT_NAME  "PB.6/PB.7"
/* TODO(LOCK): 摄像头串口具体 UART 外设与波特率待逐飞库接入后绑定 */

/* =====================================================================
 * 三、DRV8701E 双电机驱动引脚（EN=PWM 占空比，PH=DIR 方向）
 *   驱动板 P4 口仅引出 EN_1/PH_1/EN_2/PH_2 + GND；
 *   nSLEEP 由板载物理开关 S1 控制，MCU 无权操作（AGENTS 一-13）。
 *   主板电机连接器 P14/P15 → MCU 侧 P7.4~P7.7 与 P5.0~P5.3。
 *   默认映射：P7 口四线 = 左/右轮 EN/PH；P5 口四线为备用组，
 *   具体 EN/PH 与连接器对应关系 TODO(LOCK) 待原理图终版锁定。
 * ===================================================================== */
#define MOTOR_L_EN_PORT     P7      /* 左轮 EN_1（PWM） */
#define MOTOR_L_EN_BIT      5       /* P7.5 */
#define MOTOR_L_PH_PORT     P7      /* 左轮 PH_1（DIR） */
#define MOTOR_L_PH_BIT      4       /* P7.4 */

#define MOTOR_R_EN_PORT     P7      /* 右轮 EN_2（PWM） */
#define MOTOR_R_EN_BIT      7       /* P7.7 */
#define MOTOR_R_PH_PORT     P7      /* 右轮 PH_2（DIR） */
#define MOTOR_R_PH_BIT      6       /* P7.6 */

/* 备用电机引脚组（P5.0~P5.3，若终版原理图映射到 P14/P15 对调则启用） */
#define MOTOR_ALT_EN1_PORT  P5
#define MOTOR_ALT_EN1_BIT   0
#define MOTOR_ALT_PH1_PORT  P5
#define MOTOR_ALT_PH1_BIT   1
#define MOTOR_ALT_EN2_PORT  P5
#define MOTOR_ALT_EN2_BIT   2
#define MOTOR_ALT_PH2_PORT  P5
#define MOTOR_ALT_PH2_BIT   3

/* =====================================================================
 * 四、舵机接口（硬件 PWM 输出，无软件 PWM）
 *   默认绑 P13 (PA.0)；可替换：P16(PA.2) / P17(PA.4) / P22(PA.6)。
 *   TODO(LOCK): 具体硬件 PWM 通道/定时器待逐飞库接入后绑定。
 * ===================================================================== */
#define SERVO_PIN_P13_PA0   0       /* 默认 */
#define SERVO_PIN_P16_PA2   1
#define SERVO_PIN_P17_PA4   2
#define SERVO_PIN_P22_PA6   3
#define SERVO_PIN_SEL       SERVO_PIN_P13_PA0

/* =====================================================================
 * 五、编码器接口（连接器 P18=左轮、P19=右轮，GH1.25-6P 含 A/B/Z）
 *   TODO(LOCK): P18/P19 → MCU 具体引脚与计数外设（CCP/PCA/定时器门控）
 *   待原理图终版锁定，锁定前以占位值维护契约形状。
 * ===================================================================== */
#define ENC_L_A_PORT        P1      /* 占位：左轮 A 相 */
#define ENC_L_A_BIT         0
#define ENC_L_B_PORT        P1      /* 占位：左轮 B 相 */
#define ENC_L_B_BIT         1
#define ENC_R_A_PORT        P1      /* 占位：右轮 A 相 */
#define ENC_R_A_BIT         2
#define ENC_R_B_PORT        P1      /* 占位：右轮 B 相 */
#define ENC_R_B_BIT         3

/* =====================================================================
 * 六、系统 10ms tick 与调试串口
 *   TODO(LOCK): 定时器通道与波特率待逐飞库接入后绑定。
 * ===================================================================== */
#define SYS_TICK_MS         10      /* 控制环固定节拍（AGENTS 一-14） */

#endif /* HAL_CONFIG_H */