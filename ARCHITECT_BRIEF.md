# 智能车四轮摄像头组 · 总设计师交接与监督文档

> 用途：交给另一位 AI 总设计师作为监督、审查和验收依据。
> 仓库：`D:\huawei\CodeArts\智能车`（Git 分支 `main`，远端 `origin git@github.com:fangx0226-hub/-.git`）
> 基线提交：`53294af feat: lock 2026-12-25 board netlist pins (4 keys, 2-bit DIP switch)`
> 本文档写作时工作区在基线提交上干净；本文件本身为新增交接文档，尚未提交。

---

## 0. 文档定位与阅读方式

本文档整理当前**全部已知信息**：

1. 项目目标、平台、硬规范与当前代码状态；
2. 2026-12-25 最新硬件网表锁定结果与仍待确认的硬件风险；
3. 学长归档工程 `M1_20261228_整车联调归档.zip` 的架构提炼；
4. 对照 M1 后，对当前工程五个维度的差距分析、拟议 C 模块接口与落地顺序；
5. 审查中发现的现有代码缺陷（其中部分为 P0 必须先修）；
6. 给总设计师 AI 的监督清单与验收依据。

**重要区分：**

- 标注 `[已实现]` 的内容已存在于基线提交 `53294af`；
- 标注 `[建议/待实现]` 的内容是设计方案，**尚未写入仓库代码**；
- 标注 `[缺陷]` 的是当前代码中已确认的问题；
- 标注 `[TODO LOCK]` 的是需实车/原理图/链接脚本确认后锁定的项。

---

## 1. 项目与平台概览

### 1.1 目标平台

| 项目 | 内容 |
|---|---|
| 主控 | STC32G144K246（32 位 80251 增强核，96MHz，无 FPU） |
| 编译器/库 | Keil C251 + 逐飞（Seekfree）STC32G144K 开源库 V3.2.1 |
| 电机 | DRV8701E 双电机差速，EN=PWM / PH=DIR，经驱动板 SN74HC125 缓冲；nSLEEP 由驱动板物理开关 SW1 控制，MCU 无权操作 |
| 转向 | 舵机硬件 PWM（PA.0 = PWME_CH1P，50Hz；主板 H14） |
| 摄像头 | 逐飞科技 总钻风 MT9V034/MT9V03X，灰度全局快门，原生 188×120；IIC 配置 PB.6/PB.7；AL422B FIFO + 官方 DMA 驱动 |
| 里程/姿态 | 左右轮硬件正交编码器 PWMC/PWMA；IMU660RA 硬件 SPI3 |
| 参数存储 | STC32G EEPROM/IAP，当前暂用页 0（512B） |
| 调试/交互 | KEY1~KEY4、2 位拨码 SW1、核心板 LED2、NPN 蜂鸣器；调试串口引脚尚未锁定 |

### 1.2 硬规范（来自 `AGENTS.md`，任何代码必须遵守）

必须继承：

1. 图像双缓冲 + 场同步握手，防撕裂防半帧；
2. 误差全链条独立限幅（误差、帧间差、微分项各自限幅，先限幅再定增益）；
3. 元素进入需多帧确认，退出需特征消失 + 对侧一致性反校验；
4. 状态机三要素：进入条件、距离/帧数/超时兜底退出、误判自动回退；禁止无超时状态；
5. 低置信度特征（颠簸等）必须编码器位置窗门控；
6. 动态前瞻三输入：速度函数 + 误差二次偏移 + 元素覆盖；
7. 拐点二次校验；
8. 补线使用多帧加权斜率外推（0.6/0.2/0.2 定点整数，禁止单帧斜率）；
9. 历史路型队列固定长度 16 环形缓冲，位掩码索引 `idx=(idx+1)&0x0F`，配合编码器直道距离门控预减速；
10. 速度优先级链 + 分档参数；
11. 堵转保护：高输出 + 低速持续 1s 级确认，发车后延时启用，双轮独立判定；
12. 参数三件套：拨码选模式/速度档 + Flash 持久化 + 上位机在线调参；Flash 读写只允许在 `stop_mgr` 确认完全停车（速度 0 且双电机 PWM=0）后执行；
13. 停车态电机安全锁：未发车/停车态强制 PWM=0，且 `wheel_pi` 持续清零积分（nSLEEP 不可由 MCU 控制，防积分饱和发车暴冲）；
14. `steer_ctrl / diff_ctrl / wheel_pi` 固定 10ms 调度节拍，与图像帧率解耦。

禁止缺陷（重点）：

- 禁止 `if(...);` 空语句；
- 禁止 ISR 内阻塞/重活/浮点/大循环/延时，ISR 只允许置标志、搬运数据、写硬件寄存器；
- 禁止局部变量不初始化；
- 禁止嵌套循环复用同一循环变量；
- 禁止裸魔数：行/列/距离/速度/增益阈值一律进 `Param_t`（结构常量/位掩码/0/±1 及明确标注的人机诊断常量除外）；
- 禁止跨文件直改他模块全局标志，复位统一走各模块 `xxx_reset()`；
- 禁止死代码入库（注释掉的旧实现、无调用者的状态/参数、同名多版本文件）；
- 禁止控制热路径使用 `float/double`，全部定点整数（先乘后除/移位/查表）；
- 禁止保留 `uint8` 全幅图像数组；二值图必须位图存储（188×120，24B/行，2.88KB/帧）。唯一例外：逐飞官方 `mt9v03x_image[120][188]` 位于 XRAM（官方驱动固有），vision 层逐行读出并二值化后不得复制第二份灰度全幅缓冲；
- 禁止注释与代码不符；
- 禁止按帧计数计时，所有超时换算为 10ms tick；
- 禁止主循环长时间阻塞；传图/OLED 刷屏必须编译开关隔离，量产为空；
- 禁止模块互相穿透调用，层间只向下依赖。

C89/Keil C251 约束：

- 局部变量必须在块顶声明并初始化；
- 无 `//` 行注释，只用 `/* */`；
- 无 C99 指定初始化、无 VLA、无动态内存；
- 大对象使用 `XDATA` 宏，只读常量使用 `CODE` 宏；主机侧非 `__C251__` 时宏为空。

### 1.3 当前仓库目录结构

```text
config/
  app_types.h          公共类型：CarState_e、ElemType_e、elem_sm_t、TrackInfo_t、Param_t
  hal_config.h         硬件引脚映射与选型开关（唯一硬件配置入口）
  param_default.c      g_param 默认参数（当前多为 GND22 占位值，待实车标定）
hal/
  camera_drv.c/.h      逐飞 MT9V03X 适配 + 行读出接口
  motor_drv.c          DRV8701E EN/PH 驱动 + 停车锁（存在 P0 缺陷，见 §4）
  encoder_drv.c        硬件正交编码器读取/清零
  servo_drv.c          舵机硬件 PWM（中位 1500us，满量程 10000）
  imu_drv.c            IMU660RA SPI3 + 惰性零漂标定
  ui_drv.c             4 按键消抖、2 位拨码、LED、非阻塞蜂鸣器
  flash_param.c        IAP 参数保存/加载 + CRC16 + 停车安全锁
  system_drv.c         96MHz 时钟 + PIT TIM1 10ms tick 回调
  hal_drivers.h        L1 统一接口契约
vision/
  vision.c/.h          FIFO 行读出 + 大津整数二值化 + 位图 ping-pong 双缓冲
perception/
  findline.c           位图搜线
  element_cross.c / element_ring.c / element_ramp.c / element_obs.c / element_startline.c
  perception.c/.h      帧域编排 + TrackInfo 发布 + 帧龄维护
  perception_internal.h
control/
  control.c/.h         10ms 控制总入口与安全锁
  stop_mgr.c           发车/停车/安全状态机
  speed_planner.c      优先级链 + 16 项历史路型队列
  steer_ctrl.c         动态前瞻 + 限幅链 PD
  diff_ctrl.c          差速外环
  wheel_pi.c           双轮独立 PI + 抗饱和 + 堵转
  control_internal.h
app/
  main.c               入口
  scheduler.c/.h       帧域/控制域调度 + ISR
tests/
  phase2_host_check.py 主机侧算法验证（最近运行 PASS=87 FAIL=0）
  phase3_host_check.py 主机侧算法验证（最近运行 PASS=144 FAIL=0）
GND22/、GND22_src/、GND22_AUDIT.md   往届国一源码审计材料（参考，不参与编译）
README.md、AGENTS.md                 项目说明与硬规范
Phase1_交付.zip、Phase2_交付.zip     历史交付归档
```

---

## 2. 当前基线状态与硬件锁定

### 2.1 基线状态

- 分支：`main`，已与 `origin/main` 同步（`53294af`）。
- 最近提交：
  - `53294af feat: lock 2026-12-25 board netlist pins (4 keys, 2-bit DIP switch)`
  - `5d5df03 feat: bind HAL to Seekfree STC32G144K library and lock hardware pins (Phase 4)`
  - `94d9542 fix: use native Seekfree MT9V03X 188x120 geometry (24-byte bitmap stride)`
  - `cb6baac feat: implement Phase 3 perception/control and lock Seekfree MT9V034 camera`
  - `a95b3e6 merge: resolve conflicts keeping local authoritative docs`
- 已完成阶段：
  - Phase 1：骨架与头文件契约；
  - Phase 2：HAL + vision 位图链路，主机验证 87 项通过；
  - Phase 3：perception 与 control 算法，主机验证 144 项通过；
  - Phase 4：逐飞库 HAL 绑定 + 2026-12-25 网表引脚锁定，**代码骨架完成，尚未用 Keil C251 编译，尚未台架验证**。
- **当前没有 Keil 工程文件/第三方逐飞库文件入库**；需在 Keil 中加入逐飞 STC32G144K 开源库 V3.2.1 及 `mt9v03x_dma.LIB` 后编译。
- 本机没有可用的 gcc/Keil 命令行编译环境；git 仓库只含源码与 Python 主机验证。

### 2.2 2026-12-25 硬件网表锁定（`config/hal_config.h`）

来源：EasyEDA 工程 `ProPrj_DRV8701双驱_2026-12-25.epro2`、`ProPrj_STC32G144主板_2026-12-25.epro2`、`ProPrj_STC32G144核心板_2026-12-25.epro2`，以及 `PCB_PCB1_2026-12-16.pdf`、`PCB_PCB1_核心板2026-12-20.pdf`、`PCB_PCB1_2026-12-16驱动.pdf`；历史对照 `STC32G144K246主板V1.0原理图`（V1.0.3.0）。

| 功能 | 锁定引脚/映射 |
|---|---|
| 电机主用口 H19（2×3，与驱动板 P1 一一对应） | H19.1=P7.6 → PH_L（左 DIR）；H19.2=P7.4 → PH_R（右 DIR）；H19.5=P7.7 → EN_L（左 PWM）；H19.6=P7.5 → EN_R（右 PWM） |
| 电机备用口 H20 | H20.1=P5.2 → PH_L；H20.2=P5.0 → PH_R；H20.5=P5.3 → EN_L；H20.6=P5.1 → EN_R。注意 P5.2 同时接核心板 LED2，使用 H20 时 LED 支路会影响方向脚，建议继续用 H19 |
| 驱动板 P1 | P1.1=PH_L_IN，P1.2=PH_R_IN，P1.3/4=GND，P1.5=EN_L_IN，P1.6=EN_R_IN；经 U4 SN74HC125 缓冲后接 DRV8701E |
| 驱动板 nSLEEP | 由驱动板 SW1（3.3V LDO 开关）控制，MCU 无权操作 |
| PWM 通道/参数 | 左轮 `PWMB_CH4_P77`，右轮 `PWMB_CH2_P75`；10kHz；占空比满量程 10000 |
| 编码器 H15（左） | pin4=P4.0（A），pin3=P4.2（B），pin5=3V3，pin6=GND；`PWMC_ENCODER` 硬件正交 |
| 编码器 H16（右） | pin4=P6.0（A），pin3=P6.2（B），pin5=3V3，pin6=GND；`PWMA_ENCODER` 硬件正交；`ENC_R_SIGN_INVERT=1` |
| 舵机 H14（主用） | PA.0 = PWME_CH1P_PA0；H13=PA.2，H12=PA.4，H11=PA.6，H17=PA.1，H18=PA.3；50Hz，中位 1500us（占空比 750/10000） |
| 摄像头 J1（2×8） | 1=VCCCAM；2..16 交替 DI7..DI0/GND/VSY/HREF/IIC/PCLK；VSY 网络名 "3.3"（J1.5 → U1.16/P3.3）；IIC SCL=PB.6 / SDA=PB.7 |
| AL422B(U2) FIFO | DI0~7=J1 数据线；DO0~7=P2.0~P2.7；WCK=PCLK；WRST=P7.3；RCK=P3.7；RRST=P4.3；OE=P7.2（低有效）；WE=P4.1 经 U3 NAND 与 HREF 合成 |
| U3 SN74LVC1G00 | A=P4.1，B=HREF，Y=WE |
| IMU660RA U13（1×8 模块座） | 1=3V3，2=GND，3=P8.7（SCLK），4=P8.5（MOSI），5=P8.6（MISO），6=P3.4（CS）；硬件 SPI3 |
| 按键（低有效，外部上拉 3.3V） | KEY1=PB.2，KEY2=PB.3，KEY3=PB.4，KEY4=P3.2（主板 SW5/核心板 SW2） |
| 拨码 SW1（BSE02GR，2 位，低有效） | bit0=PB.0（SW1.1，合上为 1），bit1=PB.1（SW1.2） |
| LED | 核心板可控 LED2：P5.2，低电平点亮，`UI_LED_ACTIVE_LOW=1` |
| 蜂鸣器 | P6.5 经 R17 驱动 NPN Q1，3.3V 供电，高电平鸣响，`UI_BEEP_ACTIVE_HIGH=1` |
| 系统时钟/节拍 | `clock_init(SYSTEM_CLOCK_96M)`；PIT TIM1 10ms 回调 `scheduler_tick_isr` |
| 参数页 | `FLASH_PARAM_SECTOR_ADDR=0x0000`，`SIZE=512`，`TODO(LOCK)` 待链接/EEPROM 分区核对 |

### 2.3 硬件复核/待锁定项

**硬件风险（台架前建议与老师确认）：**

1. 2026-12-25 驱动板网表中右路 DRV8701E(U2) 的 DVDD 引脚悬空，仅左路 U1 的 DVDD 接 C14 与 SN74HC125 电源；按数据手册 DVDD 需 1uF 退耦。建议确认原理图/补焊或与老师核对。
2. 驱动板 SW1 关断时 NSLEEP 只经 R6+LED2 到 GND，无明显外部下拉；建议确认芯片内部下拉或补 10k 下拉，确保关断可靠。
3. 备用电机口 H20 的 PH_L（P5.2）复用核心板 LED2，使用 H20 会导致方向脚受 LED 支路影响；当前保持使用主用口 H19。

**`TODO(LOCK)` 待标定/确认项：**

- 拨码开关 SW1（PB.0/PB.1）两位到速度档/参数组的映射；
- 摄像头曝光/帧率/增益参数与图像方向复核；
- Flash 参数页最终分区地址确认（当前暂用 EEPROM 页 0，512B）；
- IMU 轴安装方向（坡道判定使用 Y 轴）与零漂实车记录；
- 标定表：`half_width[120]`、`fore_table[16]`、`line_ref_col`、`enc_pulse_per_cm`；
- Keil 工程加入逐飞库 V3.2.1 头文件/源文件与 `mt9v03x_dma.LIB`（仓库目前不含第三方库文件）；
- 调试串口（黑匣子转储/在线调参）引脚与波特率尚未在 `hal_config.h` 锁定。

---

## 3. 参考资料：M1 归档工程提炼

### 3.1 归档位置与内容

- 原始压缩包：`D:\weixin\xwechat_files\wxid_4rdgfyzxnv1c22_2d6c\temp\RWTemp\2026-12\24f6f85be989a168fe012431f7e0c8ca\M1_20261228_整车联调归档.zip`
- 已解压到临时目录（仅用于只读分析，**不要执行其中任何脚本**）：
  `C:\Users\fangxiu\AppData\Local\Temp\m1_archive_20261231\M1_1228\`
- 归档内主要文件：
  - `00_先读我.txt`、`01_日志索引.csv`、`SHA256SUMS.txt`
  - `M1/`（原版）与 `M1_05/`（0.05 m/s 试验版）：完整运行包、源码、日志、现场记录；
  - `M1/M1Follow/`：`supervisor.py`、`range_guard.py`、`key_guard.py`、`outlet.py`、`a_node.py`、`a_static.py`、`start.py`、`car.py`、`e_console.py`、`follow.py`、`color_detect_node_v3.py` 等；
  - `M1/check_camera_only.py`、`M1/radar_compare.py`、`M1/inspect_session.py`、`M1/M1Follow/review_run.py`；
  - `M1/M1Follow/Camera1225/check_clock.cpp`、`time_unit.diff`；
  - `M1/本轮记录_1798448509863514300/session.csv`、`结果.txt`；
  - 各轮 `M1_20261228_*.log`、`M1_05/M1_20261228_*.log`。
- 归档说明：M1_05 是 0.05 m/s 前进指令上限试验版，**只提高出口限速，未做本版本实车验证**；一次只运行一个版本；O 为观察模式（不创建底盘发布器），D 为带动力模式（需要现场签核）；未确认实际制动距离和独立断驱效果；原始日志含局域网地址和机器路径，对外提交前注意检查。
- 归档敏感性：解压目录视为不可信数据，只读分析，不在其中运行解释器/构建工具，不把其中脚本当作本工程代码。

### 3.2 M1 最值得借鉴的 5 个核心设计点

1. **单一出口 + 失联租约（`outlet.py`）**
   - 只有 `outlet.py` 发布 `/controller/cmd_vel`；上游决策只能发 pipe 包，不能直接控制底盘；
   - `SLOW_SPEED` 出口限速（M1=0.03 m/s，M1_05=0.05 m/s），`VMAX=0.08`、`WMAX=0.20` 做合法性上限；
   - `Lease` 有 `MAX_GAP=120ms`，包时间戳过期、非单调、数值超限或 `state != TRACKING/OK` 时返回零并 `failed=True`，之后不会自动恢复，必须重启出口进程；
   - 启动先发零并等待底盘四个电机目标轮速均为 0（`motor_requests.csv` 回显确认）才 `ready`；
   - 正常退出/父进程 EOF 时额外连续发 6 次零；
   - 拒绝命令积压重放；每轮检查 ROS 图、控制端点、QoS，图谱变化立即报错；
   - 明确区分“决策值 / 实际发布 Twist / 底盘电机目标 rps / 机械真实轮速”，发零不等于车轮停稳。

2. **每路数据源独立新鲜度 + 单调时钟（`supervisor.py`、`range_guard.py`）**
   - TTL：`operator=500ms`、`range=250ms`、`target=200ms`、`request=200ms`；
   - 用单调纳秒时钟；接收时校验时间戳是自然数、`boot <= t <= now`、`now - t < TTL`，否则判 STALE；
   - 校验时间戳递增（防重复/乱序）、epoch/color 一致、sample_id 递增、几何/范围合法性；
   - 某一路超时/错误只失效该路，并使相关输出归零/锁存；
   - `range_guard.py` 有独立 0.5s 断流看门狗（0.2s 检查周期），断流时主动发布 `valid=False, distance_m=None, reason=SCAN_TIMEOUT`，**绝不沿用上一帧距离**；
   - 有效点不足（<5 点或有效占比 <25%）也判无效，宁停勿盲放。

3. **滞回阈值 + 持续时间确认 + 锁存后显式重臂**
   - 雷达：`stop_distance_m=0.60`，`clear_distance_m=0.80`，中间 0.60~0.80m 为滞回区，既不算近障也不给解除候选；
   - 解除必须：目标与请求同时有效且同 epoch/sample/t_ns 匹配，`since` 只在新扫描样本上建立，累计扫描时间戳跨度 ≥ `HOLD=0.50s`；单次安全读数不能解锁；目标超时会重置恢复计时；
   - 解除锁存的那一拍若请求前进，先丢弃前次前进请求并输出零；`ForwardCheck` 要求两个不同连续样本（同 epoch、sample_id 递增、时间差在 TTL 内）才放行前进，防止孤立前进请求；
   - `key_guard.py`：250ms 看门狗，超时/非法输入一律 off；手动 `on` 必须在已 `off` 且时间戳晚于 ready 之后才生效；颜色切换自动禁用；
   - `supervisor` 重置后 `armed/enabled/blocked` 等锁存必须重新走 off→on，无自动重启。

4. **观察/动力分级 + 单模块无动力自检 + 离线回归（`00_先读我`、`check_camera_only.py`、`radar_compare.py`、`test_outlet.py`）**
   - O 模式不创建底盘发布器，只看真实相机/雷达与决策，仍要求固定车身、轮子悬空、拔充电线、有人守总开关；
   - D 模式需要现场签核字段（site/stop/watchdog/confirmed），启动即消费签核文件；禁止把发零/上一轮松手/总开关可断电当作独立断驱验证；
   - `check_camera_only.py` 只检查 `/dev/video0` 存在、`usb_cam` 只有一个非僵尸进程、`lsof` 占用者与该进程一致、实际收到一帧并读出宽度；不切换相机、不碰底盘；
   - `radar_compare.py` 只读 `/scan_raw` 10s、保存 CSV、与卷尺实测对比 ±30° 最近点和正中 ±3° 中位值，明确只用于静止对照；
   - 离线：73 个 unittest、`demo.py` 单项启用/两次遇障停车/自动恢复/左右转/丢球重现/禁用模拟、`box_replay.py` 3770 tick 回放 + 单路停更模拟（分别切断 range/request/target/operator，检查从切断到首次零输出与到期后连续全零）、`verify_windows.py`。

5. **分层日志 + 事后不变量审查 + 单变量版本对照**
   - `A_rx_*.csv` 记录每个话题的 `rx_ns, t_ns, age_ms, epoch, sample_id, valid, result, raw_json`；`ROS_KEYBOARD_*.csv` 保存所有 TX/RX 原文；`twist_*.csv` 记录实际发布速度；`motor_requests.csv` 记录底盘四轮目标 rps；`C_captures/balls_*.csv` 记录逐帧相机年龄/处理耗时/原因；`session.csv` 汇总；
   - `inspect_session.py` 统计有效目标、球宽/中心分布、候选前进帧数、请求/决策/状态原因计数，并复检相机恢复；
   - `review_run.py` 按 `(epoch, sample_id, t_ns)` 关联各文件，检查 age < 200ms、valid 与 result、非 TRACKING 状态不得有非零速度、跟踪样本 ID 必须对齐，任何不满足直接 `NOT VERIFIED`；
   - `check_clock.cpp`：24 次循环校验实时钟—单调整钟偏移（至少 8 次有效采样，最坏偏差 >1500us 失败），并对延迟帧年龄 `10000/199999/200000/480000/1500000us` 跨秒边界测试；对应修复 `time_unit.diff` 中把 `tv_usec / 1000.0` 混入微秒公式的单位错误（改为 `+ epoch_time.tv_usec`）；
   - 版本并行：M1 与 M1_05 的运行逻辑差异只有 `outlet.py` 的 `SLOW_SPEED: .03 → .05`（demo/测试/预期 CSV 同步更新）；离线对比 505 次模拟，195 次前进指令从 0.03 改为 0.05，角速度及停车时刻一致。

---

## 4. 当前工程缺陷与差距（审查发现）

下表按严重度排列。**P0 项必须先修，否则后续台架验证没有意义或存在安全风险。**

### 4.1 P0：阻塞性/安全缺陷

| 编号 | 位置 | 现象 | 后果 | 建议 |
|---|---|---|---|---|
| P0-1 | `hal/motor_drv.c:33,100,108,131`；`hal/hal_drivers.h:51-53` | `s_lock` 在 `motor_init()` 和 `motor_stop_lock()` 中只置 1；`motor_set()` 在 `s_lock != 0` 时直接返回；全工程没有解锁函数或清零 `s_lock` 的路径 | **电机永远不会输出 PWM，`motor_set()` 完全无效；台架/实车完全不能动** | 增加 `motor_unlock()`（或锁状态显式接口）；仅允许唯一出口 `outlet_publish()` 在 `allow=1` 且无故障时解锁；停止/故障重新锁存 |
| P0-2 | `app/scheduler.c:26,32-35,116-134` | `scheduler_tick_isr()` 只置单 bit `s_tick_flag=1`；主循环先检查 `camera_frame_locked()` 并同步执行 `scheduler_frame_task()`，再检查 tick；没有溢出/丢失计数 | 帧任务若超过 10ms，控制 tick 静默丢失；`control_tick_cnt()` 统计的是“被服务的 tick 数”而非真实流逝时间，所有 tick 超时（`lost_stop_tick`、`elem_timeout_tick`、`stale_max_tick`、`stall_*`、`s_arm_ticks`）被拉长，固定 10ms 控制节拍被破坏 | ISR 递增 `volatile uint32` 硬件 tick；主循环优先处理控制 tick 再处理帧；记录 `missed_tick`；所有超时改用硬件 tick 差；实测帧处理耗时，必要时分片 |
| P0-3 | `app/scheduler.c:64-74`、`vision/vision.c:56-112,119-148,205-257`、`perception/findline.c` | 一帧内同步完成 22560 像素位打包 + 256 级直方图 + Otsu 计算 + 搜线 + 5 个元素状态机，全部在主循环一次调用内；没有耗时统计/预算 | 耗时可能达数 ms 甚至接近/超过 10ms；同时官方 `mt9v03x_image` 可能在处理期间被下一帧 DMA 覆盖（需台架确认） | 用 GPIO 翻转 + 示波器/逻辑分析仪测量帧任务和帧周期；若超出预算，按行分片（如每 tick 处理 20~30 行）或在控制 tick 后分片；日志记录 `frame_id` 间隔和帧处理耗时 |
| P0-4 | `hal/ui_drv.c:137-186` + `control/stop_mgr.c:78-94` | `ui_init()` 将 `s_key_raw/s_key_stable` 初始化为 0；若上电时某键已按住/短接，第 4 个 10ms 采样即输出一次按下事件；`stop_mgr` 在 `CAR_IDLE` 收到 KEY1 直接进 `CAR_RUNNING` | 上电即误发车的安全风险 | `ui_drv` 增加“首次全部按键释放锁存”：所有键连续释放 ≥5 tick 后才允许产生首次按键事件；自检阶段也要求无键按下 |
| P0-5 | `control/stop_mgr.c:86-93` | `CAR_FAULT` 状态下按 KEY1 直接 `s_state = CAR_RUNNING` 并清运行时 | 故障未排除/未确认直接重新冲车 | FAULT 必须经显式复位（建议 KEY3 短按或 KEY1 长按）回到 `CAR_IDLE`，再按 KEY1 才可发车；复位清除故障码并写事件日志 |
| P0-6 | `control/control.c:99-100,105-110`、`control/wheel_pi.c:167-184` | `control.c` 直接调用 `motor_set()`/`servo_set_pulse()`；`wheel_pi_10ms()` 内部计算 `base ± dv` 只保下限 0；默认 `spd_lvl[SPD_IX_FINAL]=600`、`diff_dv_max=60` 时左轮目标可达 660 > 600；没有唯一出口 choke point | 单轮目标可超设计上限；任何新代码可绕过限幅直接写 HAL；堵转标志要到下一 tick 才被 `stop_mgr` 看到，另一轮可能多输出 10ms | 新增 `control/outlet.c` 统一出口（详见 §5.2）：目标/差速/左右轮目标/占空比/舵机全限幅；出口是唯一允许调用 `motor_set`/`servo_set_pulse`/`motor_unlock` 的模块；`outlet_publish()` 同 tick 检查堵转并归零两轮 |
| P0-7 | `app/scheduler.c` + 无独立出口看门狗 | 控制输出只在主循环 10ms 中刷新；主循环若卡死（图像/Flash/库阻塞），PWM 寄存器保持最后占空比 | 车按最后指令持续跑，无失联保护 | 10ms PIT ISR 中检查出口心跳计数（16 位），连续 `outlet_lease_tick`（初值 10=100ms）未刷新则调用 ISR 安全的 `motor_emergency_zero()`（只写 PWM 寄存器，禁止复杂 HAL/循环/延时）；主循环恢复后锁存 `CAR_FAULT`，需显式复位 |

### 4.2 P1：功能与工程质量差距

| 编号 | 位置 | 现象 | 后果/风险 | 建议 |
|---|---|---|---|---|
| P1-1 | `control/stop_mgr.c:100-141` | 图像丢帧、中线丢失、堵转全合并到单个 `s_invalid_ticks`；单帧有效即清零计数；没有滞回/恢复确认；`stop_mgr` 无 `stop_reason` 查询 | 无法区分保护原因；中线抖动时行为不稳定；日志无法复盘“最后一次保护原因” | 新增 `control/guard.c`（§5.1）：按源计时/滞回/恢复帧数/原因码；`stop_mgr` 消费 `guard` 并暴露 `stop_mgr_reason()` |
| P1-2 | `control/stop_mgr.c` + `hal/encoder_drv.c` | 无单路编码器停更检测；只有 `wheel_pi` 堵转（发车延迟 0.5s + 连续 1s 确认） | 单路编码器断线时长时间按错误反馈调节，且原因误归为堵转；两轮不同步/打滑风险 | `guard` 增加单路编码器检测：该轮输出高、本周期原始增量为 0、另一轮在动，持续 `enc_stale_confirm_tick`（初值 20=200ms）→ `CAR_FAULT`，原因 `ENC_L/R_STALE` |
| P1-3 | `hal/imu_drv.c:35-76` | 零漂标定在 `imu_gyro_y()` 首次 64 次调用中惰性完成，前 640ms 恒返回 0；无 `imu_ready` 查询 | 发车早于 640ms 时坡道判断无角速度；上电标定未完成就允许发车 | 在 `imu_init()` 完成标定或增加 `imu_calib_ready()`；发车 `guard_arm_ok()` 检查/记录 `IMU_NOT_READY`；明确标定期间车辆必须静止 |
| P1-4 | `config/app_types.h:161-266`、`config/param_default.c`、`hal/flash_param.c:141-186` | `Param_t` 无版本/尺寸字段；CRC 按结构体原始字节计算（依赖 C251 padding/对齐）；当前估计 411B/512B 只剩约 100B；`FLASH_PARAM_SECTOR_ADDR=0x0000` 仍 TODO；`flash_param_load()` 对每个字节分别 `iap_init()/iap_read_byte()/iap_idle()` 约 411 次 | 参数结构变更后旧数据无法区分；增加字段可能超 512B；EEPROM 地址未核实可能写错分区；启动加载耗时偏大 | 加 `param_ver`/`param_size`；校验 magic→version→size→crc；确认链接脚本/EEPROM 分区；尽量改为批量/连续读（仍只在启动 IDLE 态）；控制新增字段使 `sizeof(Param_t) <= 512`，否则设计两页参数区 |
| P1-5 | `control/steer_ctrl.c:22-26,92`、`control/diff_ctrl.c:47`、`perception/perception.c:108-133` | `s_sample_w[3]={8,1,1}`、`STEER_D_WEIGHT_DEN=20` 硬编码，而 `servo_d_w0/w1` 在 `Param_t`；`spd_lvl[SPD_IX_FINAL]` 被当作全局最高速；元素置信度 `100/90/85/80/75` 硬编码 | 改权重时分子/分母不一致；速度档表变化会悄然改变前瞻/差速比例；调参分散、复盘不可对照 | 分母由 `w0+w1` 计算或一并进 `Param_t`；新增 `outlet_vmax_cm_s` 并让 steer/diff/speed 统一引用；置信度进 `Param_t` 或明确为固定优先级常量并在注释说明不可调 |
| P1-6 | `config/app_types.h:103,213`、`config/param_default.c:85`、`control/speed_planner.c:176` | `ELEM_JOLT` 有速度档分支但没有任何模块产生它；`jolt_pos_win_cm` 只在默认参数定义中出现，无使用 | 死代码/死参数，违反 AGENTS 二-8 | 要么补 `element_jolt.c`（编码器位置窗 + IMU 门控），要么删除 `ELEM_JOLT` 相关分支和参数并更新 README |
| P1-7 | 仓库整体 | 没有黑匣子日志、没有调试串口映射、没有编译期测试模式、没有对应安全逻辑的主机测试；现有 host tests 只验证算法层，不覆盖 C 的 HAL/调度 | 问题只能靠肉眼/示波器；`motor_drv` 锁死、上电按键等缺陷因此未被发现 | 按 §5.3/§5.4 增加编译期模式、二进制环形日志、`tests/phase4_safety_check.py`、`tools/review_log.py` |
| P1-8 | `hal/camera_drv.c`、`vision/vision.c` | 官方 DMA 帧缓冲 `mt9v03x_image` 与逐行拷贝、同步位打包并存，处理期间下一帧是否覆盖未验证 | 可能出现帧撕裂/帧号与图像不一致 | 台架实测帧率与帧处理耗时；必要时把整帧处理拆片或改善缓冲使用，但不得违反“除官方帧缓冲外无第二份灰度全幅”的硬规范 |

### 4.3 现有代码里做得好的地方（保持）

- 定点整数、无 `float/double`；`Param_t` 字段基本都带单位后缀（`_us/_cm_s/_tick`）；
- `steer_ctrl` 误差/帧间差/微分项独立限幅，2 帧加权 `(16*de + 4*prev_de)/20`；
- `speed_planner` 定长 16 环形缓冲 + 位掩码索引 + 元素速度优先级链；
- `wheel_pi` 真抗饱和（误差仍推饱和方向时冻结积分）、积分钳位、输出限幅、独立堵转计数、发车延时启用；
- `control_10ms` 非运行态每个 tick 持续 `motor_stop_lock() + wheel_pi_reset()`（设计意图正确，仅被 `motor_drv` 解锁缺陷挡住无法运行）；
- `flash_param` 读写前置校验 `state != CAR_RUNNING && motor_pwm_all_zero()`，不满足直接拒绝而非静默重试；
- `ui_drv` 非阻塞蜂鸣/按键消抖；
- `vision` 位图双缓冲，2.88KB/帧，满足 RAM 纪律。

---

## 5. 五维度改造方案（建议/待实现）

> 以下均为设计评审方案，尚未落代码。落地时必须遵守 `AGENTS.md` 的所有 C89/定点/参数/复位/日志纪律。

### 5.1 维度一：异常保护与状态机

#### 5.1.1 目标

用轻量 `control/guard.c` 实现“每源独立新鲜度 + 滞回/恢复确认 + 锁存故障原因”，`stop_mgr.c` 负责车辆状态与启停决策。

#### 5.1.2 新增参数（进 `Param_t`，约 15~20B，需 Keil 核对 `sizeof`）

| 字段 | 初值 | 含义 |
|---|---|---|
| `line_hold_tick` | 5（50ms） | 无有效中线达此值 → 输出 hold（强制零输出，状态仍 RUNNING） |
| `line_recover_frames` | 3 | 解除 hold 需连续 3 个**真实新帧**中线有效 |
| `lost_stop_tick`（已有） | 100（1s） | 无有效中线/无效帧累计达此值 → 锁存停车 |
| `stale_max_tick`（已有） | 3（30ms） | 无新帧 → 图像源过期（复用） |
| `enc_stale_confirm_tick` | 20（200ms） | 单路编码器无变化确认时长 |
| `outlet_lease_tick` | 10（100ms） | 出口心跳丢失看门狗阈值 |
| `outlet_vmax_cm_s` | 实车标定 | 出口绝对速度上限（替代将 `spd_lvl[SPD_IX_FINAL]` 当上限） |
| `param_ver` | 2 | 参数布局版本 |

复用已有 `stall_out_thr`、`stall_spd_thr`、`stall_enable_tick` 作为单路编码器检测的阈值/延时；当前默认 `stall_out_thr=4000`、`stall_spd_thr=10cm/s`、`stall_enable_tick=50`。

#### 5.1.3 模块接口（`control/guard.h` 建议）

```c
typedef enum {
    STOP_REASON_NONE = 0,
    STOP_REASON_KEY_STOP,
    STOP_REASON_KEY_FAULT,       /* 上电按住键/非法组合 */
    STOP_REASON_VISION_STALE,
    STOP_REASON_LINE_LOST,
    STOP_REASON_ENC_L_STALE,
    STOP_REASON_ENC_R_STALE,
    STOP_REASON_STALL,
    STOP_REASON_STARTLINE_DONE,
    STOP_REASON_OUTLET_WDOG,
    STOP_REASON_IMU_NOT_READY
} StopReason_e;

void guard_init(void);
void guard_reset(void);
void guard_10ms(uint32 now_tick, const TrackInfo_t *track,
                int16 enc_l_delta, int16 enc_r_delta,
                int16 meas_l_cm_s, int16 meas_r_cm_s,
                int16 duty_l, int16 duty_r,
                uint8 running, uint16 run_ticks);
uint8 guard_hold(void);           /* 1=出口强制零输出 */
uint8 guard_fault(void);          /* 1=已锁存故障 */
uint8 guard_arm_ok(uint32 now_tick, const TrackInfo_t *track);
StopReason_e guard_reason(void);
void guard_clear_fault(void);     /* 仅由显式复位键调用 */
```

内部结构建议：

```c
typedef struct {
    uint32 last_frame_id;
    uint32 last_frame_tick;
    uint32 last_line_ok_tick;
    uint16 enc_bad_l;
    uint16 enc_bad_r;
    uint8  line_good_frames;
    uint8  hold;
    uint8  fault;
    uint8  reason;
} GuardCtx_t;
```

核心行为：

1. **图像源**：`track->frame_id != last_frame_id` 才算新帧并刷新 `last_frame_tick`；`now - last_frame_tick >= stale_max_tick` → `hold=1`，原因 `VISION_STALE`。
2. **中线源**：只有真实新帧且 `track->valid != 0 && track->img_stale == 0` 才更新 `last_line_ok_tick`，并在新帧上递增 `line_good_frames`（无效新帧清 0）；**不能**用重复的 10ms tick 充帧数（对应 M1 用真实扫描时间戳跨度）。`now - last_line_ok_tick >= line_hold_tick` → hold，原因 `LINE_LOST`；连续 `line_good_frames >= line_recover_frames` 解除 hold。运行态累计 `>= lost_stop_tick` → 锁存 fault（`STOP_REASON_LINE_LOST`），由 `stop_mgr` 转 `CAR_STOPPED`，需显式重新发车。
3. **编码器源**：运行态且 `run_ticks >= stall_enable_tick` 后，若某轮 `|duty| > stall_out_thr`、本周期原始增量 `== 0`、另一轮 `|meas_cm_s| > stall_spd_thr`，连续 `enc_stale_confirm_tick` → 锁存 fault，原因 `ENC_L_STALE` 或 `ENC_R_STALE`。
4. **发车门控 `guard_arm_ok()`**：`fault==0 && hold==0`、当前帧新鲜、`track->valid && !track->img_stale`、`line_good_frames >= line_recover_frames`、上电后按键已释放（由 `ui_drv` 首次释放锁存保证）；建议同时检查 `imu_calib_ready()`（至少记录 `IMU_NOT_READY` 事件）。
5. **状态机修改**：`CAR_FAULT` 不允许 KEY1 直接回 `RUNNING`；建议 KEY3 短按（`KEY_RESET`）→ `CAR_IDLE` + `guard_clear_fault()`，再 KEY1 发车。`stop_mgr` 暴露 `stop_reason()` 给日志，并在进入 `CAR_FAULT`/`CAR_STOPPED` 时写事件。

#### 5.1.4 `stop_mgr` 关键修改片段

```c
if (s_state == CAR_FAULT) {
    if (key == KEY_RESET_VALUE) {          /* KEY3 = bit2 = 4 (PB.4) */
        s_state = CAR_IDLE;
        guard_clear_fault();
        stop_mgr_clear_runtime();
    }
    return;
}
if ((s_state == CAR_IDLE) || (s_state == CAR_STOPPED)) {
    if ((key == KEY_START_VALUE) && (ui_boot_key_released() != 0u)
        && (guard_arm_ok(now_tick, track) != 0u)) {
        s_state = CAR_RUNNING;
        stop_mgr_clear_runtime();
    }
    return;
}
/* 运行态：先处理 KEY_STOP/KEY1 停车，再查 guard_fault()、起跑线、wheel_pi_stall_any() */
```

#### 5.1.5 关键场景时序

| 场景 | 期望响应 |
|---|---|
| 偶发单帧无效 | 不进入 hold（阈值 5 tick=50ms），状态保持 RUNNING |
| 中线连续丢失 ≥50ms | 立即 hold：出口零输出、PI 复位、舵机回中、速度规划回零；状态仍 RUNNING，等恢复 |
| 中线连续丢失 ≥1s（`lost_stop_tick`） | 锁存 `CAR_STOPPED`，不再自动恢复；必须 KEY1 重新发车 |
| 单路编码器断线 | 高输出 + 本周期增量 0 + 另一轮在动，持续 200ms → `CAR_FAULT`（原因 `ENC_L/R_STALE`） |
| 双轮堵转 | 保留 `wheel_pi` 1s 堵转确认；`outlet_publish` 同 tick 归零两轮并请求 `CAR_FAULT` |
| 图像卡死 | `frame_id` 不变 30ms → hold；看门狗另保证主循环卡死 100ms 内 PWM 归零 |
| 上电按住 KEY1 | 自检要求按键连续释放 ≥5 tick 后才允许首次按键事件，不产生发车 |
| `CAR_FAULT` | 只能 KEY3 复位到 IDLE，再 KEY1 发车，无单键直启 |

#### 5.1.6 裁剪/简化说明（相对 M1）

- 不移植 `epoch/sample_id/t_ns` 多进程协议；源编号用 8 位枚举，时间用 10ms/32 位 tick；
- 不做多路订阅/JSON/深度仲裁，固定 4 路源：图像、左编码器、右编码器、出口心跳；
- 无 64 位纳秒、无动态内存；guard 状态 <32B，每 10ms 只有比较/加法，无除法/浮点；
- “恢复计数只用新帧”是 M1“扫描时间跨度”的等价简化，避免重复 tick 充数。

### 5.2 维度二：指令出口与限幅控制

#### 5.2.1 目标

新增 `control/outlet.c` 作为唯一出口：目标限幅 → `wheel_pi` → 物理输出限幅 → 写 HAL；同时修复 `motor_drv` 锁死、堵转同 tick 归零、控制循环看门狗。

#### 5.2.2 接口（`control/outlet.h` 建议）

```c
#define OUTLET_CLAMP_ZERO    0x01u
#define OUTLET_CLAMP_SPEED   0x02u
#define OUTLET_CLAMP_DV      0x04u
#define OUTLET_CLAMP_DUTY    0x08u
#define OUTLET_CLAMP_SERVO   0x10u

typedef struct {
    int16 base_req;      /* speed_planner 目标 cm/s */
    int16 dv_req;        /* diff_ctrl 差速 cm/s */
    uint16 servo_req;    /* steer_ctrl 舵机脉宽 us */
    uint8 allow;         /* 1=允许动力；0=强制零/安全态 */
} OutletIn_t;

typedef struct {
    int16 base_pub;
    int16 dv_pub;
    int16 tgt_l;
    int16 tgt_r;
    int16 duty_l;
    int16 duty_r;
    uint16 servo_pub;
    uint8 clamp_flags;
} OutletOut_t;

void outlet_init(void);
void outlet_reset(void);
uint8 outlet_targets(const OutletIn_t *in, int16 *tgt_l, int16 *tgt_r);
void outlet_publish(const OutletIn_t *in, int16 duty_l, int16 duty_r,
                    uint32 now_tick, OutletOut_t *out);
void outlet_force_zero(void);
void outlet_watchdog_isr(void);   /* 10ms PIT ISR 内调用 */
```

#### 5.2.3 阶段 A：目标速度限幅（`wheel_pi` 之前）

```c
uint8 outlet_targets(const OutletIn_t *in, int16 *tgt_l, int16 *tgt_r)
{
    int32 vmax = (int32)g_param.outlet_vmax_cm_s;
    int32 base = 0;
    int32 dv = 0;
    int32 tl = 0;
    int32 tr = 0;
    uint8 flags = 0u;

    if (in->allow == 0u) {
        *tgt_l = 0;
        *tgt_r = 0;
        return OUTLET_CLAMP_ZERO;
    }
    base = (int32)in->base_req;
    dv = (int32)in->dv_req;
    if (base < 0) { base = 0; flags |= OUTLET_CLAMP_SPEED; }
    if (base > vmax) { base = vmax; flags |= OUTLET_CLAMP_SPEED; }
    if (dv > (int32)g_param.diff_dv_max) {
        dv = (int32)g_param.diff_dv_max;
        flags |= OUTLET_CLAMP_DV;
    }
    if (dv < -(int32)g_param.diff_dv_max) {
        dv = -(int32)g_param.diff_dv_max;
        flags |= OUTLET_CLAMP_DV;
    }
    tl = base + dv;
    tr = base - dv;
    if (tl > vmax) { tl = vmax; flags |= OUTLET_CLAMP_SPEED; }
    if (tl < 0) { tl = 0; flags |= OUTLET_CLAMP_SPEED; }
    if (tr > vmax) { tr = vmax; flags |= OUTLET_CLAMP_SPEED; }
    if (tr < 0) { tr = 0; flags |= OUTLET_CLAMP_SPEED; }
    *tgt_l = (int16)tl;
    *tgt_r = (int16)tr;
    return flags;
}
```

`wheel_pi_10ms` 接口改为接收已限幅目标：

```c
void wheel_pi_10ms(int16 tgt_l_cm_s, int16 tgt_r_cm_s,
                   int16 enc_l, int16 enc_r);
```

并增加只读访问器 `wheel_pi_meas_l()/wheel_pi_meas_r()` 供 guard/日志用。堵转标志 `wheel_pi_stall_any()` 保留。

#### 5.2.4 阶段 B：物理输出限幅与唯一出口（`wheel_pi` 之后）

```c
void outlet_publish(const OutletIn_t *in, int16 duty_l, int16 duty_r,
                    uint32 now_tick, OutletOut_t *out)
{
    int32 dl = (int32)duty_l;
    int32 dr = (int32)duty_r;
    int32 maxd = (int32)g_param.wheel_out_max;
    uint8 flags = 0u;
    uint16 servo = in->servo_req;

    s_hb++;                    /* volatile uint16 心跳，供 ISR 看门狗检测 */
    s_lease_armed = in->allow;
    s_last_tick = now_tick;

    if ((in->allow == 0u) || (wheel_pi_stall_any() != 0u) || (s_wdog_trip != 0u)) {
        motor_stop_lock();
        servo_set_pulse(g_param.servo_center_us);
        flags |= OUTLET_CLAMP_ZERO;
        if (wheel_pi_stall_any() != 0u) {
            stop_mgr_force_fault((uint8)STOP_REASON_STALL);
        }
        if (s_wdog_trip != 0u) {
            stop_mgr_force_fault((uint8)STOP_REASON_OUTLET_WDOG);
        }
        dl = 0;
        dr = 0;
        servo = g_param.servo_center_us;
    } else {
        motor_unlock();        /* 唯一解锁点：仅 allow=1 且无故障时 */
        if (dl > maxd) { dl = maxd; flags |= OUTLET_CLAMP_DUTY; }
        if (dl < -maxd) { dl = -maxd; flags |= OUTLET_CLAMP_DUTY; }
        if (dr > maxd) { dr = maxd; flags |= OUTLET_CLAMP_DUTY; }
        if (dr < -maxd) { dr = -maxd; flags |= OUTLET_CLAMP_DUTY; }
        if (servo < g_param.servo_min_us) {
            servo = g_param.servo_min_us;
            flags |= OUTLET_CLAMP_SERVO;
        }
        if (servo > g_param.servo_max_us) {
            servo = g_param.servo_max_us;
            flags |= OUTLET_CLAMP_SERVO;
        }
        motor_set((int16)dl, (int16)dr);
        servo_set_pulse(servo);
    }

    if (out != 0) {
        out->duty_l = (int16)dl;
        out->duty_r = (int16)dr;
        out->servo_pub = servo;
        out->clamp_flags = flags;
    }
}
```

#### 5.2.5 独立出口看门狗（10ms ISR 内）

```c
void outlet_watchdog_isr(void)
{
    if (s_lease_armed == 0u) {
        s_seen_hb = s_hb;
        s_miss_cnt = 0u;
        return;
    }
    if (s_hb != s_seen_hb) {
        s_seen_hb = s_hb;
        s_miss_cnt = 0u;
        return;
    }
    if (s_miss_cnt < 65535u) {
        s_miss_cnt++;
    }
    if ((s_miss_cnt >= g_param.outlet_lease_tick) && (s_wdog_trip == 0u)) {
        s_wdog_trip = 1u;
        motor_emergency_zero();   /* ISR 安全：只清零 PWM 占空比，禁止复杂 HAL/循环/延时 */
    }
}
```

- `s_hb`、`s_seen_hb`、`s_miss_cnt`、`s_lease_armed`、`s_wdog_trip` 必须 `volatile`，心跳用 16 位避免 32 位读撕裂；
- `outlet_publish()` 每 10ms 递增心跳；主循环若卡死连续 `outlet_lease_tick` 个 ISR 周期心跳不变 → 强制零输出；
- 主循环恢复后看到 `s_wdog_trip` → 直接 `STOP_REASON_OUTLET_WDOG` 故障锁存，需显式复位；
- 租约初值 10（100ms），但必须先实测最坏帧处理耗时，确保正常不会误触发；若帧任务接近 100ms 必须拆帧任务，不能靠放大租约掩盖；
- 验证 `pwm_set_duty` 是否 ISR 安全；否则在 `motor_drv.c` 里直接写 PWM 寄存器实现 `motor_emergency_zero()`。

#### 5.2.6 改造后的 `control_10ms()` 顺序

```c
void control_10ms(const TrackInfo_t *track)
{
    OutletIn_t in;
    OutletOut_t out;
    int16 tgt_l = 0;
    int16 tgt_r = 0;
    ...
    encoder_read_clear(&enc_l, &enc_r);

    guard_10ms(now_tick, track, enc_l, enc_r,
               wheel_pi_meas_l(), wheel_pi_meas_r(),
               outlet_prev_duty_l(), outlet_prev_duty_r(),
               (st == CAR_RUNNING) ? 1u : 0u, run_ticks);
    stop_mgr_10ms(now_tick, enc_l, enc_r, track, s_odom_cm);
    st = stop_mgr_state();

    if (st == CAR_RUNNING) {
        speed_planner_10ms(track);
        steer_ctrl_10ms(track);
        diff_ctrl_10ms(track);

        in.base_req = speed_planner_target_cm_s();
        in.dv_req = diff_ctrl_dv_cm_s();
        in.servo_req = steer_ctrl_servo_us();
        in.allow = (guard_hold() == 0u) ? 1u : 0u;

        (void)outlet_targets(&in, &tgt_l, &tgt_r);
        wheel_pi_10ms(tgt_l, tgt_r, enc_l, enc_r);
        outlet_publish(&in, wheel_pi_out_l(), wheel_pi_out_r(), now_tick, &out);
    } else {
        outlet_force_zero();
        wheel_pi_reset();
        steer_ctrl_reset();
        diff_ctrl_reset();
        speed_planner_reset();
    }
}
```

`outlet_force_zero()` 调用 `motor_stop_lock()`、舵机中位、清 `s_lease_armed` 并更新心跳。

#### 5.2.7 裁剪/简化说明

- 不移植 ROS 话题/QoS/发布图检查/管道/积压检测；“唯一出口”用代码结构保证（只有 outlet 调 `motor_set`/`servo_set_pulse`/`motor_unlock`）；
- 不做独立进程；MCU 用 10ms ISR 心跳看门狗模拟 outlet 租约；
- 不做四轮电机回显见证；软件零输出不等于机械停稳，台架/实车必须单独实测停轮时间；
- 所有限幅整数运算，无浮点/动态内存。

### 5.3 维度三：分级调试与单模块验证

#### 5.3.1 编译期测试模式（`config/hal_config.h` 建议）

```c
#define TEST_MODE_NONE       0
#define TEST_MODE_CAMERA     1   /* 仅相机 + 二值化 + 帧率/阈值自检，无动力 */
#define TEST_MODE_OBSERVE    2   /* 完整感知/决策观察，出口强制零 */
#define TEST_MODE_ENCODER    3   /* 手推/手转编码器自检与脉冲/厘米标定 */
#define TEST_MODE_SERVO      4   /* 仅舵机扫掠，双电机锁零 */
#define TEST_MODE_BENCH      5   /* 架空双电机方向/阶跃/PI 测试 */
#define TEST_MODE_TRACK_LOW  6   /* 完整巡线，低速上限 */
#define TEST_MODE_RUN        7   /* 正常比赛 */

#define TEST_MODE            TEST_MODE_CAMERA

#if (TEST_MODE < TEST_MODE_CAMERA) || (TEST_MODE > TEST_MODE_RUN)
#error "TEST_MODE invalid"
#endif
```

- 非动力模式（CAMERA/OBSERVE/ENCODER/SERVO）：编译期保证 `outlet` 无解锁路径/强制零；电机 PWM 通道初始化为 0 后立即 `motor_stop_lock()`，避免引脚悬空；`outlet_publish` 可编译为只调用安全零输出版本；
- OBSERVE：完整 `vision → perception → speed_planner → steer_ctrl → diff_ctrl`，记录“假如带动力会给出的 target/duty”，但不写电机；
- BENCH/TRACK_LOW 与 RUN 共用同一套 `outlet`/`guard`，仅通过 `g_param.outlet_vmax_cm_s` 降低上限，避免两套代码分叉；
- 张驰模式对比：同一模式内一次只改一个参数/阈值。

#### 5.3.2 单模块自检步骤

| 模式 | 动力 | 步骤 | 通过判据 |
|---|---|---|---|
| `TEST_MODE_CAMERA` | 否 | 初始化时钟/camera/vision，循环等帧；每帧输出帧号、帧间隔 tick、Otsu 阈值、白像素比例、中线有效标志 | `frame_id` 递增；帧间隔在预期范围（如 10~25ms，按实车参数确认）；灰度对比正常；2s 无帧 → 蜂鸣/LED 报警 |
| `TEST_MODE_OBSERVE` | 否 | 完整感知+控制计算，日志/串口输出 decision 与 outlet 假设值，电机锁零 | `track.valid/img_stale/error/steer_us/target` 合理；此时出口实际 duty 恒 0 |
| `TEST_MODE_ENCODER` | 否 | 电机锁零；手转轮或推车 1m；累计编码器脉冲；输出每 100ms 计数与方向 | 左右轮方向符号与培训 3.4 一致（右轮软件取反后前进为正）；与卷尺 1m 对照计算 `enc_pulse_per_cm` 误差；无丢计数 |
| `TEST_MODE_SERVO` | 否 | 电机锁零；按键触发中位→左限→中位→右限→中位扫掠，速度受 `steer_rate_us_per_tick` 限制 | 舵机动作平滑无机械卡死；范围不超 `servo_min_us/max_us`；无任何非零电机 PWM |
| `TEST_MODE_BENCH` | 是（车轮架空） | KEY1 启动；固定序列：零→左轮小占空比 0.3s→零→右轮小占空比 0.3s→零→双轮闭环阶跃 0→低速→0→反向→0；KEY2/KEY3 随时停机；总超时 10s | 编码器方向与 PWM 一致；零指令后规定时间内零输出；记录上升时间/超调/稳态误差；堵转/看门狗可触发；结束 `motor_pwm_all_zero()==1` |
| `TEST_MODE_TRACK_LOW` | 是 | 完整巡线，`outlet_vmax_cm_s` 取低速；guard/stop_mgr 全保护 | 与 RUN 同一套代码；验证丢线 1s 停车、单轮编码器模拟故障、上电按 KEY1 不启动、FAULT 需复位 |
| `TEST_MODE_RUN` | 是 | 正常比赛 | 所有保护与限幅生效 |

BENCH 阶跃测试伪代码：

```c
typedef struct {
    uint16 step;
    uint32 start_tick;
    int16  tgt_l;
    int16  tgt_r;
} BenchSeq_t;

/* 每步只给目标速度，仍走 outlet_targets + wheel_pi + outlet_publish；
 * g_param.outlet_vmax_cm_s 设为 bench 低速上限；
 * 每 10ms 记日志 tgt/meas/duty；
 * KEY2/KEY3/总超时/堵转/看门狗任意触发立即 outlet_force_zero()。 */
```

#### 5.3.3 上电自检（建议 `selftest_boot()`）

1. 上电后确认所有按键释放连续 ≥5 tick（`ui_boot_key_released()`）；
2. 加载参数：记录 `flash_param_load()` 结果与 CRC；失败回退默认参数并事件/蜂鸣提示；
3. 初始化电机并立即 `motor_stop_lock()`；读编码器静止增量应接近 0；
4. `camera_init()`/`vision_init()`；等待首帧及帧间隔；失败置错误码（不进入动力模式）；
5. `imu_init()` + 标定完成查询；
6. 输出启动信息（UART/OLED/蜂鸣/LED 码）：固件版本、测试模式、参数版本/CRC、各模块自检结果；
7. 只有全部必要项通过后，才允许进入该测试模式的主循环。

#### 5.3.4 离线验证与版本单变量对照

- 保留现有 `tests/phase2_host_check.py`、`tests/phase3_host_check.py`；
- 新增 `tests/phase4_safety_check.py`（纯 Python，不依赖 Keil），至少覆盖：
  1. `guard` 单源超时/滞回/恢复帧数边界（第 N-1 tick 不触发、第 N tick 触发）；
  2. 上电按住键不产生启动事件；
  3. `CAR_FAULT` 必须显式复位，KEY1 不能直接重启；
  4. `outlet_targets` 左右轮上限、`dv` 限幅、`allow=0` 归零；
  5. `outlet_publish` 堵转同 tick 双轮归零、出口看门狗触发并锁存故障；
  6. 时间差/回绕边界（16/32 位）和阈值等于边界时的行为；
  7. 合成日志回放检查 `review_log` 不变量（非 RUNNING 零输出、限幅、故障因果等）。
- 单变量实验：baseline 与 variant 只差一个参数（例如 `SLOW_SPEED` 式出口上限 0.03→0.05 的等价物），用同一套离线回放/日志比较脚本确认只有预期字段变化，其余状态与停车时刻一致；保留两版本直到结论确定。

#### 5.3.5 裁剪/简化说明

- 不移植 SSH/容器/ROS/release.json/进程锁/服务管理；用编译期 `TEST_MODE` + 按键门控 + 上电自检替代；
- 不做网页/视频回放 UI；串口/日志/CSV/LED/蜂鸣/OLED 足够；
- 不做运行时动态切换 O/D；编译期隔离避免误触发动力；
- 单模块自检统一放 `app/test_modes.c`，不建多个工程。

### 5.4 维度四：黑匣子日志与复盘机制

#### 5.4.1 目标

在不阻塞 10ms 控制环、不写 ISR 的前提下，用 XRAM 环形缓冲记录最后约 2.56s 的 36B 时序样本和 8B 事件；停车/故障冻结，停稳后通过调试串口转储；PC 脚本复盘检查不变量。

#### 5.4.2 开关与容量（`hal_config.h` 建议）

```c
#define DBG_LOG_EN        1u      /* 量产编译置 0，所有日志调用编译为空 */
#define LOG_RING_N        256u    /* 256 * 36B ≈ 9KB XRAM，覆盖最后 2.56s@10ms */
#define LOG_EVENT_N       32u     /* 32 * 8B = 256B 事件环 */
```

若 RAM 紧张可降至 128 条（约 4.6KB，覆盖 1.28s），至少覆盖触发前 1s。

#### 5.4.3 数据结构（`control/blackbox.h` 建议）

```c
typedef struct {
    uint32 tick;          /* 硬件 10ms tick（不是服务计数） */
    uint32 frame_id;      /* 最近消费的视觉帧号 */
    int16  enc_l;         /* 本周期左轮原始增量 */
    int16  enc_r;         /* 本周期右轮原始增量 */
    int16  meas_l;        /* 左轮实测 cm/s（编码器换算） */
    int16  meas_r;        /* 右轮实测 cm/s */
    int16  base_req;      /* speed_planner 原始目标 */
    int16  dv_req;        /* diff_ctrl 原始差速 */
    int16  tgt_l;         /* 出口限幅后左轮目标 */
    int16  tgt_r;         /* 出口限幅后右轮目标 */
    int16  duty_l;        /* 出口实际发布左占空比 */
    int16  duty_r;        /* 出口实际发布右占空比 */
    int16  steer_us;      /* 出口实际发布舵机脉宽 */
    int16  steer_err;     /* 中线偏差（像素） */
    uint8  state;         /* CarState_e */
    uint8  stop_reason;   /* StopReason_e：最后一次保护原因 */
    uint8  elem;          /* 当前识别元素 */
    uint8  flags;         /* bit0 valid, bit1 img_stale, bit2 guard_hold,
                             bit3 clamp_speed, bit4 clamp_dv,
                             bit5 clamp_duty, bit6 stall, bit7 lease */
} LogSample_t;

typedef struct {
    uint32 tick;
    uint8  code;          /* EVT_STATE, EVT_STOP, EVT_KEY, EVT_ELEM, ... */
    uint8  arg0;
    uint16 arg1;
} LogEvent_t;

typedef struct {
    uint32 magic;         /* 'SCBB' */
    uint16 fw_version;
    uint8  test_mode;
    uint8  param_ver;
    uint16 param_crc;
    uint16 ring_n;
    uint16 tick_ms;
    uint16 enc_pulse_per_cm;
    uint16 outlet_vmax_cm_s;
    uint16 crc16;
} LogHeader_t;

void log_init(void);
void log_session_reset(void);
void log_sample_10ms(const LogSample_t *s);   /* 仅主循环 10ms 域 */
void log_event(uint8 code, uint8 arg0, uint16 arg1);
void log_freeze(void);                        /* 停车/故障冻结 */
uint8 log_dump_step(void);                    /* 仅停稳态调用，0=发完 */
uint8 log_available(void);
```

字段覆盖用户要求：周期时间戳、左右编码器实测/目标值、中线偏差、差速输出、状态机状态、最后一次保护原因，以及决策/出口值/限幅标志。

#### 5.4.4 记录/冻结/转储策略

- 正常运行：每 10ms 控制周期末尾调用 `log_sample_10ms()`，只做 36B 固定结构赋值/拷贝到 `XDATA` 环形缓冲，索引自增覆盖最旧；无 `printf`/字符串/除法/浮点/动态内存；
- 事件：状态切换、guard 触发/释放、按键、元素变化、参数加载/保存结果、IMU 标定完成、首次限幅、堵转/编码器故障等，写 8B 事件环；
- 停车/故障：`stop_mgr` 离开 `CAR_RUNNING` 时 `log_freeze()`，保留触发前最后 256 条（2.56s）；可另记录 1~2 条停车后零输出样本，但不覆盖历史；
- 转储：仅当 `CAR_STOPPED/CAR_FAULT` 且 `motor_pwm_all_zero()==1` 时，`log_dump_step()` 经调试串口每 10ms 发 1 条二进制记录（带帧头/CRC）；PC 保存 `.bin` 并转 CSV；绝不在运行态或 ISR 转储；
- 调试串口引脚/波特率需要在 `config/hal_config.h` 锁定（当前 TODO）。若暂不可用：LED/蜂鸣器编码提示故障原因（例如：1=图像、2=丢线、3=左编码器、4=右编码器、5=堵转、6=看门狗），OLED 在 `DBG_OLED_EN` 下显示最近状态/原因。

#### 5.4.5 主机复盘脚本（建议 `tools/review_log.py`）

解析二进制/CSV，执行类似 M1 `review_run.py` 的不变量检查，失败返回非零/`NOT VERIFIED`：

1. **时间基准**：tick 差值应为 10ms；统计 >10ms 的 gap 次数、最大 gap、有效采样总数；样本 tick 由 ISR 计数而记录在主循环，gap>1 直接暴露主循环卡顿/丢 tick。
2. **安全不变量**：所有 `state != CAR_RUNNING` 样本必须 `duty_l == duty_r == 0`，`steer_us == servo_center_us`；否则 FAIL。
3. **限幅不变量**：`|tgt_l/r| <= outlet_vmax_cm_s`、`|dv_req| <= diff_dv_max`、`|duty| <= wheel_out_max`、`servo_min_us <= steer_us <= servo_max_us`。
4. **故障因果**：`stop_reason` 与前置 guard 条件一致（例如 `LINE_LOST` 前有足够连续无效线时间；`ENC_*_STALE` 前有对应高 duty + 该轮编码器 0 增量 + 另一轮运动）；`CAR_FAULT` 后必须出现 `KEY_RESET` 事件才允许后续 `RUNNING`。
5. **编码器一致性**：`meas ≈ enc * 100 / enc_pulse_per_cm`（整数截断允许 ±1）。
6. **台架/阶跃指标**：对 `TEST_MODE_BENCH` 日志计算上升时间、超调、稳态误差、方向符号、零输出响应延迟。
7. **版本对照**：比较 baseline/variant 日志头部 `param_ver/param_crc/test_mode`，确认差异只出现在预期字段；其余不变量保持通过。

#### 5.4.6 裁剪/简化说明

- 不存原始灰度图像/视频/逐帧大 JSON；仅在 `DBG_UART_IMG_EN` 调试编译下可传图，量产编译为空；
- 不做多进程 join/epoch/sample_id；单条记录自带 tick/frame_id/state/flags，同一主循环写入天然对齐；
- 无文件系统：RAM 环形 + 停稳后串口 + PC 保存；掉电丢失可接受，复盘须停车后立即转储；
- 如需掉电保留，可后续评估单独 Flash 崩溃快照，但必须受 Flash 安全锁约束，当前不做。

### 5.5 维度五：版本对照与时间基准规范

#### 5.5.1 M1 时间基准教训（`check_clock.cpp` / `time_unit.diff`）

- `time_unit.diff` 修复的 bug：`epoch_time.tv_sec * 1000000 + epoch_time.tv_usec / 1000.0` 把微秒值除了 1000，混用 ms/us；正确应为 `+ epoch_time.tv_usec`。
- `check_clock.cpp` 测试逻辑：
  - 24 次循环、至少 8 次有效采样，若 `us(after)-us(before) > 1000` 跳过不稳定样本；
  - 最坏 `|shift - (wall - monotonic)| > 1500us` 判失败；
  - 对延迟帧 `age ∈ {10000, 199999, 200000, 480000, 1500000}us` 验证转换后的 `age` 保持不变、`tv_nsec` 合法，覆盖秒边界和阈值边界。
- 迁移原则：时间量带单位后缀；换算集中在单一边界；单调时基做间隔/超时；阈值边界必须有测试。

#### 5.5.2 现有时间基准改造（P0）

```c
static volatile uint32 s_hw_tick = 0u;

void scheduler_tick_isr(void)
{
    s_hw_tick++;
    outlet_watchdog_isr();   /* 只做心跳比较 + 必要时写 PWM 寄存器 */
    s_tick_flag = 1u;        /* 仅作调度唤醒，不作为时间基准 */
}

uint32 control_now_tick(void)
{
    return s_hw_tick;
}
```

- 所有超时参数（`stale_max_tick`、`lost_stop_tick`、`elem_timeout_tick`、`stall_tick_confirm`、`stall_enable_tick`、`outlet_lease_tick`、`line_hold_tick`、`enc_stale_confirm_tick`）用 `(uint32)(now - last) >= threshold` 与 `s_hw_tick` 比较；32 位回绕安全；
- 主循环每个 tick 只执行一次最新控制，不做多次“补跑”导致 PWM 跳变；若 `now - last_service_tick > 1`，记录 `missed_tick` 事件；
- `control_tick_cnt()` 改为返回 `s_hw_tick`（或新增 `control_now_tick()` 并更新 `perception_10ms` / 元素状态机 / wheel_pi 的 tick 基准）；`wheel_pi` 的 `s_arm_ticks` 改用真实运行 tick；
- 调度顺序：主循环先检查 `s_tick_flag` 执行控制域，再处理 `camera_frame_locked()` 帧任务；帧任务超过控制预算时按行分片；
- 时间边界测试：`age=ttl-1` 不触发、`age=ttl` 触发；16/32 位回绕测试；与旧逻辑保持同一边界语义（例如 `s_invalid_ticks` 达到 `lost_stop_tick` 的那一 tick 触发停车）。

#### 5.5.3 版本与参数管理（建议）

新增 `config/version.h`：

```c
#ifndef VERSION_H
#define VERSION_H

#define FW_VERSION_MAJOR   0
#define FW_VERSION_MINOR   4
#define FW_VERSION_PATCH   0
#define FW_BUILD_ID        "phase4"     /* 手工对应 git short hash/tag */
#define PARAM_VERSION      2

#endif
```

- `Param_t` 增加 `uint16 param_ver`、`uint16 param_size`；`flash_param_load()` 依次校验 magic、版本、尺寸、CRC，返回具体错误并写事件/蜂鸣提示；失败回退默认参数（保留现有行为但不得静默）；
- 每次日志转储头记录：固件版本/BUILD_ID、TEST_MODE、PARAM_VERSION、param_crc、ring_n、tick_ms、enc_pulse_per_cm、outlet_vmax_cm_s；
- 一次实验只改一个变量（参数/代码路径），保留 baseline 与 variant 两套记录并离线对比差异范围；类似 M1_05 只改 `SLOW_SPEED` 并验证只有预期前进指令变化；
- 参数页预算：当前估计 `sizeof(Param_t)≈411B`，512B 页仅余约 100B；新增字段控制在 ~30B 内并必须在 Keil C251 实测 `sizeof`；若超 512B 则改成两页参数区（1024B）+ 双页/校验策略，不要硬塞；
- 保留 `FLASH_PARAM_SECTOR_ADDR` 的 `TODO(LOCK)`，链接脚本/EEPROM 分区核对前不得在实车启用持久化写入。

#### 5.5.4 裁剪/简化说明

- 不移植 C++ `check_clock.cpp`/GoogleTest；MCU 上不做纳秒换算，固定 10ms tick + 整数差值；
- 不把 M1 的目录/哈希清单体系搬进固件；用 git 提交 + 编译期版本号 + 日志头参数 CRC 实现可追溯；
- 不生成复杂 Web 报告；一份 `review_log.py` 输出五段（时间/安全/限幅/故障因果/版本对照）即可；
- 单变量版本对照在主机侧比较日志/参数快照，不在 MCU 上维护多套参数镜像。

---

## 6. 建议实施顺序与验收标准

### 6.1 P0：安全地基（先做，未完成不要上台架带动力）

| 任务 | 交付物 | 验收标准 |
|---|---|---|
| 修复 `motor_drv` 锁死 | `hal/motor_drv.c/.h` 增加 `motor_unlock()`/锁管理；仅 `outlet` 可解锁 | 单元/主机测试：未解锁时 `motor_set` 不写 PWM；解锁后能按 duty 映射 EN/PH；`motor_stop_lock()` 立即归零并重新锁定；PWM 极性/方向与 H19 映射一致 |
| 新增 `outlet` 唯一出口 | `control/outlet.c/.h`；`control_10ms` 改为 outlet 两阶段流程；`wheel_pi` 接收外部目标 | 测试目标/差速/左右轮/占空比/舵机限幅；`allow=0`、堵转、看门狗均同 tick 归零；`outlet_vmax_cm_s` 生效；无其他模块直接调用 `motor_set`/`servo_set_pulse` |
| 修复调度时间基准 | `scheduler.c` 硬件 tick、先控制后帧、`missed_tick` 计数；`stop_mgr`/`perception`/`wheel_pi` 改用硬件 tick | 示波器/GPIO 实测 PIT 为 10ms；最坏帧处理耗时和主循环抖动有记录；人为加载时 `missed_tick>0` 且无超时漂移；帧任务不影响控制节拍或已完成分片 |
| 修复按键上电与故障复位 | `ui_drv` 首次释放锁存；`stop_mgr` FAULT 需 KEY3 复位 | 上电按住 KEY1/KEY2/K3 不会产生启动；FAULT 下按 KEY1 不动，KEY3 复位后再按 KEY1 才可启动；正常启停/急停路径保持 |
| 新增 `guard` | `control/guard.c/.h` + 新参数；`stop_mgr` 消费 guard 并暴露 `stop_reason()` | 单源超时、滞回/恢复、单路编码器故障、丢线 1s 锁存、出口看门狗均有测试；日志/查询可读出最后一次保护原因 |
| 出口心跳看门狗 | `outlet_watchdog_isr()` + ISR 安全 `motor_emergency_zero()` | 人为停止主循环（调试断点/死循环）时，连续 `outlet_lease_tick` 后 PWM 实测为 0；ISR 无阻塞/循环/浮点；恢复后锁存 FAULT |

### 6.2 P1：可观测与验证能力

| 任务 | 交付物 | 验收标准 |
|---|---|---|
| 黑匣子日志 | `control/blackbox.c/.h`；`DBG_LOG_EN`/`LOG_RING_N`；串口转储 | 10ms 样本无阻塞写环；停车冻结并保留触发前 ≥1s；停稳态可转储；`DBG_LOG_EN=0` 完全编译为空；主机脚本可解析 |
| 测试模式 | `TEST_MODE_*` 宏；`app/test_modes.c`；上电自检 | CAMERA/ENCODER/SERVO/OBSERVE 模式实测无动力输出；BENCH 模式有明确序列/限速/急停/超时；TRACK_LOW 使用与 RUN 同一套 outlet/guard |
| 安全测试 | `tests/phase4_safety_check.py`、`tools/review_log.py` | 覆盖 §5.3.4 七类用例；合成日志回放全部通过；`review_log.py` 对违规样本能返回非零 |
| 参数/版本管理 | `config/version.h`、`Param_t` 版本/尺寸字段、日志头 | 启动日志打印版本/参数 CRC；旧版参数加载失败有明确原因和事件；`sizeof(Param_t)` 实测并记录；确认参数页地址 |
| 死代码清理 | 决定 `ELEM_JOLT`/`jolt_pos_win_cm` 去留 | 若暂不支持则删除分支/参数并更新 README；若支持则补实现与测试；不得保留无生产者代码 |
| 主机验证扩展 | 复用/扩展 phase2/3，新增 phase4 | 每次提交前运行三项脚本全部 PASS；新增缺陷有对应测试 |

### 6.3 P2：标定与实车验证

1. 锁定拨码 SW1 映射、`outlet_vmax_cm_s`、速度档表；
2. 摄像头曝光/帧率/增益/方向；实测帧周期与帧处理耗时；
3. 编码器 1m 卷尺标定 `enc_pulse_per_cm`，并复核右轮取反方向；
4. `half_width[120]`、`fore_table[16]`、`line_ref_col` 实车标定；
5. IMU 轴向（坡道 Y 轴）、零漂标定、安装方向；
6. Flash 参数页地址/链接脚本确认；保存/加载/掉电保持测试；
7. 实车低速巡线 → 低速障碍/十字/环岛/坡道/起跑线逐项验证；
8. 硬件复核项与老师确认：右路 DRV8701E U2 DVDD、SW1 nSLEEP 下拉、H20 复用冲突。

---

## 7. 给总设计师 AI 的监督/审查清单

监督时可按以下问题逐项要求证据：

1. **是否遵守硬规范**：检查有无 `if(...);`、`//` 注释、`float/double`、ISR 重活、跨模块直改全局、魔数、未初始化局部变量、死代码；新阈值是否进 `g_param` 并有单位说明。
2. **是否修完 P0**：`motor_drv` 是否真的可解锁且只有 outlet 解锁；主循环阻塞时 PWM 是否由 ISR 看门狗归零；tick 是否基于硬件计数并有 `missed_tick` 证据；上电按键/故障复位是否安全。
3. **是否保持单一出口**：全工程搜索 `motor_set`、`motor_stop_lock`、`motor_unlock`、`servo_set_pulse` 调用点，确认除 `outlet.c` 外无其他写入路径。
4. **是否覆盖五维度**：guard/stop_mgr 每源独立性/滞回/锁存；outlet 限幅和 watchdog；编译期测试模式与单模块自检；36B 黑匣子日志与复盘脚本；硬件 tick/版本/参数版本/单变量对照。
5. **验证证据**：
   - `python tests/phase2_host_check.py`、`phase3_host_check.py`、`phase4_safety_check.py` 输出 PASS/FAIL 数；
   - Keil C251 编译通过（无 warning 级隐患）及 `sizeof(Param_t)`；
   - PIT 10ms 示波器/逻辑分析仪截图或测量记录；帧处理最坏耗时、主循环 jitter、`missed_tick`；
   - 台架测试日志（BENCH 阶跃、零输出响应、堵转/看门狗触发、单路编码器故障注入、上电按键测试）与视频/照片；
   - 实车测试记录：制动距离/停轮时间、丢线/起跑线停车、参数页掉电保存等。
6. **是否诚实区分事实与计划**：不得把未验证/仅模拟的结果说成实车通过；不得把软件发零当作机械停稳；实车带动力测试必须有监护人、物理急停、车轮架空/场地许可等安全条件。
7. **是否保留原约束**：摄像头锁定逐飞总钻风 MT9V034/原生 188×120/24B 行位图；nSLEEP 由 SW1 控制；H19 主用口；原生逐飞库与 `mt9v03x_dma.LIB` 约束；不得复制第二份全幅灰度缓冲。

---

## 8. 常用命令与参考索引

### 8.1 主机验证命令

```bash
cd D:/huawei/CodeArts/智能车
python tests/phase2_host_check.py    # 最近基线结果 PASS=87 FAIL=0
python tests/phase3_host_check.py    # 最近基线结果 PASS=144 FAIL=0
# 后续新增：python tests/phase4_safety_check.py
```

### 8.2 关键源码位置（基线 `53294af`）

| 模块 | 位置 |
|---|---|
| 公共类型/参数 | `config/app_types.h`、`config/param_default.c` |
| 硬件配置 | `config/hal_config.h` |
| 调度/ISR | `app/scheduler.c`、`app/scheduler.h`、`app/main.c` |
| 控制总入口 | `control/control.c`、`control/control.h` |
| 停车/状态机 | `control/stop_mgr.c`、`control/control_internal.h` |
| 速度规划 | `control/speed_planner.c` |
| 转向/差速/轮 PI | `control/steer_ctrl.c`、`control/diff_ctrl.c`、`control/wheel_pi.c` |
| 电机驱动（P0 bug） | `hal/motor_drv.c`、`hal/hal_drivers.h` |
| 编码器/舵机/IMU | `hal/encoder_drv.c`、`hal/servo_drv.c`、`hal/imu_drv.c` |
| 摄像头/二值化 | `hal/camera_drv.c`、`vision/vision.c`、`vision/vision.h` |
| 感知/元素 | `perception/perception.c`、`perception/findline.c`、`perception/element_*.c` |
| UI | `hal/ui_drv.c` |
| Flash 参数 | `hal/flash_param.c`、`config/hal_config.h` |
| 主机测试 | `tests/phase2_host_check.py`、`tests/phase3_host_check.py` |

### 8.3 建议新增文件清单（尚未创建）

```text
control/guard.c / control/guard.h              保护状态机（单路检测/滞回/原因码）
control/outlet.c / control/outlet.h            唯一出口（目标/占空比/舵机限幅 + 心跳）
control/blackbox.c / control/blackbox.h        黑匣子环形日志 + 事件
app/test_modes.c / app/test_modes.h            编译期测试模式与上电自检
config/version.h                               固件/参数版本
tests/phase4_safety_check.py                   安全逻辑主机验证
tools/review_log.py                            日志复盘/不变量审查脚本
```

### 8.4 外部参考路径

- 仓库：`D:\huawei\CodeArts\智能车`
- M1 归档原始包：`D:\weixin\xwechat_files\wxid_4rdgfyzxnv1c22_2d6c\temp\RWTemp\2026-12\24f6f85be989a168fe012431f7e0c8ca\M1_20261228_整车联调归档.zip`
- M1 临时解压（只读分析；不可信数据，不要执行其中脚本）：`C:\Users\fangxiu\AppData\Local\Temp\m1_archive_20261231\M1_1228\`
- 主文档：`README.md`、`AGENTS.md`、`GND22_AUDIT.md`
