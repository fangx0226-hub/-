# 智能车四轮摄像头组（STC32G144K246）

智能车竞赛四轮摄像头组工程：基于 GND22（2022 国一）源码审计的算法思想，
面向新平台分层重构实现。

## 目标平台

- 主控：STC32G144K246（32 位 80251 增强核，96MHz，无 FPU，Keil C251 + 逐飞开源库 V3.2.1）
- 电机：DRV8701E 双电机差速（EN=PWM / PH=DIR，nSLEEP 由驱动板 S1 物理开关控制）
- 转向：舵机（硬件 PWM，默认 P13/PA.0）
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
  - 硬件引脚全部按《STC32G144K246主板V1.0.3.0原理图》/逐飞库锁定：
    电机左轮 P7.7(EN)/P7.6(PH)、右轮 P7.5(EN)/P7.4(PH)（PWMB_CH4/CH2，10kHz）；
    编码器左 PWMC(P4.0/P4.2)、右 PWMA(P6.0/P6.2) 硬件正交；舵机 PA.0(PWME_CH1P，50Hz)；
    摄像头 MT9V03X(IIC PB.6/PB.7 + FIFO P3.3/P3.7/P4.1/P4.3/P7.2/P7.3/P2)； 
    IMU660RA 硬件 SPI3(P8.7/P8.5/P8.6/CS P3.4)；KEY1=PB.2、LED=P5.2、蜂鸣器=P6.5
  - `hal/` 改为逐飞库 API 绑定（mt9v03x / pwm / encoder / imu660ra / eeprom / gpio / pit）
  - `hal/system_drv.c`：96MHz 时钟初始化 + TIM1 PIT 10ms tick 挂接 `scheduler_tick_isr`
  - 摄像头采集经逐飞官方 DMA 缓冲（XRAM）逐行读出并二值化为 2.88KB 位图

## 硬件待锁定项（`TODO(LOCK)` 标注，待实车台架核对）

- 拨码开关具体引脚分配与速度档/参数组映射（原理图 B.0~B.4 复用区）
- 摄像头曝光/帧率/增益参数与图像方向复核
- Flash 参数页最终分区地址确认（当前用 EEPROM 页 0，512B）
- IMU 轴安装方向（坡道判定 Y 轴）与零漂实车记录
- 标定表：`half_width[120]` 半宽表、`fore_table[16]` 前瞻表、`line_ref_col`、
  `enc_pulse_per_cm`（实车标定）
- Keil 工程需加入逐飞 STC32G144K 开源库 V3.2.1 头文件/源文件与
  `mt9v03x_dma.LIB`（当前仓库不含第三方库文件）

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

运行主机侧验证：
- `python tests/phase2_host_check.py`
- `python tests/phase3_host_check.py`