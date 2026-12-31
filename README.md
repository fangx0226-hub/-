# 智能车四轮摄像头组（STC32G144K246）

智能车竞赛四轮摄像头组工程：基于 GND22（2022 国一）源码审计的算法思想，
面向新平台分层重构实现。

## 目标平台

- 主控：STC32G144K246（32 位 80251 增强核，96MHz，无 FPU，Keil C251 + 逐飞开源库 V3.2.1）
- 电机：DRV8701E 双电机差速（EN=PWM / PH=DIR，经驱动板 SN74HC125 缓冲；
  nSLEEP 由驱动板 SW1 物理开关控制）
- 转向：舵机（硬件 PWM，PA.0 = PWME_CH1P，主板 H14 接口）
- 感知：逐飞科技 总钻风 MT9V034（MT9V03X 灰度全局快门，原生 188×120，
  IIC 配置 PB.6/PB.7）+ AL422B(U8) FIFO 帧缓存

## 当前里程碑

- **Phase 1（完成）**：工程骨架与核心头文件契约——分层架构
  `config / hal / vision / perception / control / app(scheduler)`，
  定点类型与 `Param_t` 参数体系（Q8 定点增益 / cm 距离 / 10ms tick）
- **Phase 2（完成）**：`L1 hal/`（camera/motor/encoder/servo/imu/flash_param/ui）
  与 `L2 vision/`（FIFO 行读出 + 大津整数二值化 + ping-pong 位图双缓冲）
  实现，主机侧算法验证 55/55 通过（`tests/phase2_host_check.py`）
- **Phase 3（完成）**：`L3 perception/`（位图搜线 / 单边补线 / 多帧 0.6-0.2-0.2
  斜率外推 / 十字·环岛·坡道·障碍·起跑线五状态机 / 帧龄 img_stale）与
  `L4 control/`（stop_mgr 安全状态机 / speed_planner 16 项环形历史队列 /
  steer_ctrl 动态前瞻三输入 + 限幅链 PD / diff_ctrl 差速 / wheel_pi 真抗饱和 +
  独立堵转），调度层收敛为 `control_10ms()` 单入口；主机侧验证 142/142 通过
  （`tests/phase3_host_check.py`），培训文档 4.4 符号约定、4.5 有效帧/单边补线、
  5.1 限幅 PID、5.3 帧龄容错、5.4 固定 10ms 调度已纳入实现
- **Phase 4（代码骨架完成，待 Keil 编译 + 台架验证）**：
  - 硬件引脚按 2026-12-25《四轮摄像头+驱动》主板/核心板/DRV8701 双驱板网表锁定：
    电机主板 H19 主用口：左轮 P7.7(EN)/P7.6(PH)、右轮 P7.5(EN)/P7.4(PH)
    （PWMB_CH4/CH2，10kHz）；备用口 H20 为 P5.3(EN_L)/P5.2(PH_L)/P5.1(EN_R)/P5.0(PH_R)，
    但 P5.2 复用核心板 LED2；
    编码器 H15 左 PWMC(P4.0/P4.2)、H16 右 PWMA(P6.0/P6.2) 硬件正交；
    舵机 H14=PA.0(PWME_CH1P，50Hz；H13/H12/H11=PA.2/PA.4/PA.6)；
    摄像头 J1 2x8：MT9V03X(IIC PB.6/PB.7、VSY P3.3、PCLK→U2.WCK) +
    AL422B(U2) FIFO（P2 数据口、RCK P3.7、RRST P4.3、OE P7.2、WRST P7.3、
    P4.1 经 U3 NAND 与 HREF 合成 WE）；
    IMU660RA U13 模块座硬件 SPI3(P8.7/P8.5/P8.6/CS P3.4)；
    KEY1=PB.2、KEY2=PB.3、KEY3=PB.4、KEY4=P3.2；拨码 SW1=PB.0/PB.1；
    LED=P5.2（核心板 LED2，低有效）、蜂鸣器=P6.5（NPN 驱动，高有效）
  - `hal/` 改为逐飞库 API 绑定（mt9v03x / pwm / encoder / imu660ra / eeprom / gpio / pit）
  - `hal/system_drv.c`：96MHz 时钟初始化 + TIM1 PIT 10ms tick 挂接 `scheduler_tick_isr`
  - 摄像头采集经逐飞官方 DMA 缓冲（XRAM）逐行读出并二值化为 2.88KB 位图
- **P0 安全修复（完成，提交 `413ea26`）**：唯一出口 `outlet`、保护层 `guard`、
  硬件 tick 时间基准、电机解锁/ISR 急停、上电按键释放锁存、故障 KEY3 复位、
  参数版本/尺寸校验；主机侧验证 `tests/phase4_safety_check.py` 通过
- **P1 纯软件骨架（工作区，主机侧验证；未 Keil 编译/未台架）**：
  - `config/version.h` 固件版本/BUILD_ID/PARAM_VERSION；
  - `control/blackbox.c/.h` 黑匣子（`DBG_LOG_EN` 隔离、36B 样本环 + 8B 事件环、
    冻结与停稳态分步转储）；
  - `app/test_modes.c/.h` 与 `TEST_MODE_*` 编译期开关（默认 `TEST_MODE_CAMERA`；
    非动力模式编译期无电机解锁路径）；
  - `tools/review_log.py` 日志复盘与合成日志自测（违规样本返回非零）；
  - 新增 `tests/phase5_p1_software_check.py`

## 硬件待锁定项（`TODO(LOCK)` 标注，待实车台架核对）

- 拨码开关 SW1（PB.0/PB.1 两位已锁定）到速度档/参数组的映射待标定
- 摄像头曝光/帧率/增益参数与图像方向复核
- Flash 参数页最终分区地址确认（当前用 EEPROM 页 0，512B）
- IMU 轴安装方向（坡道判定 Y 轴）与零漂实车记录
- 标定表：`half_width[120]` 半宽表、`fore_table[16]` 前瞻表、`line_ref_col`、
  `enc_pulse_per_cm`（实车标定）
- Keil 工程需加入逐飞 STC32G144K 开源库 V3.2.1 头文件/源文件与
  `mt9v03x_dma.LIB`（当前仓库不含第三方库文件）
- 硬件复核：2026-12-25 驱动板网表中右路 DRV8701E(U2) 的 DVDD 引脚悬空，
  仅左路 U1 的 DVDD 接 C14 与 SN74HC125 电源；按数据手册 DVDD 需 1uF 退耦，
  建议台架前确认原理图/补焊，必要时与老师核对

## 开发硬规范

代码生成/修改必须遵守 `AGENTS.md` 约束清单（必继承优点 + 禁止缺陷，
依据 `GND22_AUDIT.md` 国一源码深度审计）。

## 目录结构

```
config/       公共契约：类型/Param_t、引脚映射、参数默认值
hal/          L1 硬件驱动抽象层（逐飞库绑定：camera/motor/encoder/servo/imu/ui/eeprom/system）
vision/       L2 二值化层（FIFO 读出+同步二值化+ping-pong 位图）
perception/   L3 搜线与元素层（TrackInfo 生产者，Phase 3 完成）
control/      L4 决策控制层（10ms 固定节拍，Phase 3 完成）
app/          调度层（10ms 控制域/帧域双域解耦）
tests/        主机侧算法验证（Phase 2: Otsu/CRC16/位打包；Phase 3: 搜线/控制/状态机）
```

运行主机侧验证（全部为电脑侧静态/模型验证，不代表 Keil 编译或实车结果）：
- `python tests/phase2_host_check.py`
- `python tests/phase3_host_check.py`
- `python tests/phase4_safety_check.py`
- `python tests/phase5_p1_software_check.py`
- `python tools/review_log.py --selftest`