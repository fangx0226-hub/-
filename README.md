# 智能车四轮摄像头组（STC32G144K246）

智能车竞赛四轮摄像头组工程：基于 GND22（2022 国一）源码审计的算法思想，
面向新平台分层重构实现。

## 目标平台

- 主控：STC32G144K246（32 位 80251 增强核，无 FPU，Keil C251 + 逐飞开源库）
- 电机：DRV8701E 双电机差速（EN=PWM / PH=DIR，nSLEEP 由驱动板 S1 物理开关控制）
- 转向：舵机（硬件 PWM，默认 P13/PA.0）
- 感知：AL422B(U8) FIFO 帧缓存 + 摄像头（型号宏解耦，默认 MT9V034）

## 当前里程碑

- **Phase 1（完成）**：工程骨架与核心头文件契约——分层架构
  `config / hal / vision / perception / control / app(scheduler)`，
  定点类型与 `Param_t` 参数体系（Q8 定点增益 / cm 距离 / 10ms tick）
- **Phase 2（完成）**：`L1 hal/`（camera/motor/encoder/servo/imu/flash_param/ui）
  与 `L2 vision/`（FIFO 行读出 + 大津整数二值化 + ping-pong 位图双缓冲）
  实现，主机侧算法验证 55/55 通过（`tests/phase2_host_check.py`）
- **Phase 3（待启动）**：`L3 perception/` 搜线与元素状态机、
  `L4 control/` 转向/差速/双轮 PI

## 硬件待锁定项（`TODO(LOCK)` 标注，待实车原理图终版绑定）

- 电机引脚组：P7.4~P7.7（主用）与 P5.0~P5.3（备用）对应 P14/P15 关系
- 编码器 P18/P19 → MCU 具体引脚与计数外设通道
- 舵机 PWM 通道号（P13 默认，P16/P17/P22 可切换）
- 摄像头配置串口（PB.6/PB.7）外设与波特率
- IAP 参数扇区地址、IMU/按键/拨码/蜂鸣 GPIO 引脚
- 标定表：`half_width[120]` 半宽表、`fore_table[16]` 前瞻表（实车标定）

## 开发硬规范

代码生成/修改必须遵守 `AGENTS.md` 约束清单（必继承优点 + 禁止缺陷，
依据 `GND22_AUDIT.md` 国一源码深度审计）。

## 目录结构

```
config/       公共契约：类型/Param_t、引脚映射、参数默认值
hal/          L1 硬件驱动抽象层（唯一碰寄存器的层）
vision/       L2 二值化层（FIFO 读出+同步二值化+ping-pong 位图）
perception/   L3 搜线与元素层（TrackInfo 生产者，Phase 3）
control/      L4 决策控制层（10ms 固定节拍，Phase 3）
app/          调度层（10ms 控制域/帧域双域解耦）
tests/        主机侧算法验证（Otsu/CRC16/位打包/静态纪律扫描）
```

运行主机侧验证：`python tests/phase2_host_check.py`