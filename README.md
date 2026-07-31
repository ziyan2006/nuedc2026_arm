# STM32F103 二自由度机械臂控制系统

本项目以 `STM32F103C8T6` 为控制器，驱动肩部 RMD-S-5005 RS485 电机和肘部 MS4005 V3 CAN 电机组成二维平面机械臂，并提供 Windows 本地网页控制台。系统支持末端坐标运动、零位标定、PD42S1 步进升降、末端电磁铁、270°腕部舵机、A4 纸四点坐标标定，以及 MaixCAM2 自动抓取放置任务。

可直接在浏览器离线打开的操作手册：[`README.html`](README.html)。

> **安全提示：** 本系统会直接驱动机械臂。首次操作必须空载、低速、清空运动范围，并准备好电机电源侧的物理断电手段。网页 `STOP` 只是软件急停，不能替代断电。

## 当前能力

- 二连杆逆运动学：在第一、第二象限点击目标点，固件计算关节目标并执行点到点运动。
- 实时姿态显示：显示肩角 `J1`、肘角 `J2`、末端 `(X,Y)` 和肘部坐标；标定后即使电机失能，人工摆动也会刷新姿态。
- 安全状态机：默认失能；关节限位、不可达目标、通信反馈超时和运动超时均会拒绝或停止运动。
- 零位标定与自动恢复：将当前人工摆直姿态的双关节机械角偏置保存到 STM32 Flash；首次保存后，上电读取电机机械角即可恢复姿态，无需重复标定。
- 肩部调参与重力补偿：网页可读取、临时应用和确认保存肩部 RMD PID；默认关闭的外层重力补偿采用限幅、缓斜坡目标角前馈，补偿参数仅保留在 RAM。
- 整体升降：PD42S1 TTL 光耦版使用 `PA0` 脉冲、`PA1` 方向、`PA4` 使能；当前无机械限位时采用“人工最高点确认 + 顶/底两档软行程”。
- 末端电磁铁：`PB5` 输出 MOSFET 驱动信号；高电平吸附、低电平释放；上电默认释放。
- 腕部舵机：`PA8 / TIM1_CH1` 输出 `50 Hz` PWM，支持 `0°～270°` 位置控制；上电自动回到 `135°` 中位并持续保持。
- A4 纸四点标定：网页引导按 `LB → RB → RT → LT` 记录四角，STM32 使用最小二乘相似变换拟合纸面坐标，并将结果保存到独立 Flash 页。
- MaixCAM2 下位机接口：`PB10/PB11 / USART3` 提供 `115200 8N1` 视觉任务通道，支持 CRC16、任务序号幂等、状态回传和自动抓取放置。
- Windows 网页控制台：使用 Chrome/Edge Web Serial，通过 `start_ui.bat` 一键启动。

## 版本状态与下一步

当前分支已完成以下正式适配：

- 肩部 `RMD-S-5005 RS485` 与肘部 `MS4005 V3 CAN`；
- PD42S1 步进升降的顶部参考、顶/底两档软行程和端点互锁；
- `PB5` 电磁铁与 `PA8` 腕部 270°位置舵机；
- 关节零位临时标定、Flash 保存和上电恢复；
- A4 纸四点标定、Flash 持久化、纸面坐标移动和网页轮廓显示；
- MaixCAM2 专用 USART3 协议与自动抓取放置状态机。

仍需实机完成：A4 四角与中心误差验收、腕部相对旋转误差验收、连续 20 次抓取放置测试，以及 UART 线束抗干扰验证。

## 系统参数

| 参数 | 当前值 |
| --- | --- |
| 主控制器 | STM32F103C8T6（64 KB Flash / 20 KB RAM） |
| 关节电机 | 肩部 `RMD-S-5005 RS485`（ID=1）+ 肘部 `MS4005 V3 CAN`（ID=1） |
| 连杆长度 | `L1 = 122.69 mm`，`L2 = 122.69 mm` |
| 理论最大半径 | `245.38 mm` |
| 肩关节范围 `J1` | `0°～180°` |
| 肘关节范围 `J2` | `-150°～+150°` |
| 默认关节速度 | `5 RPM`（约 `30°/s`） |
| 电机通信 | 肩部：USART2 `PA2/PA3` → XY-485 → RMD RS485，`115200 8N1`；肘部：CAN1 `PA12/PA11` → SN65HVD230 → MS4005 V3，`1 Mbps` |
| 升降驱动 | 正点原子 PD42S1 TTL 光耦版，`1 kHz` 低有效步进脉冲 |
| 末端电磁铁 | `PB5` 高电平吸附，需外接 MOSFET/继电器驱动 |
| 腕部舵机 | `PA8 / TIM1_CH1`，`50 Hz`，`500～2500 μs` 映射 `0°～270°` |
| 当前推荐主机连接 | USB-TTL / CH340，经 `PA9/PA10`，`115200 8N1` |
| MaixCAM2 任务接口 | `PB10/PB11 / USART3`，`115200 8N1`，3.3 V TTL，CRC16-CCITT-FALSE |
| A4 标定 Flash 页 | `0x0800F400`；关节零位页 `0x0800F800`；升降页 `0x0800FC00` |

## 坐标与工作空间

- 肩关节轴心是原点 `(0, 0)`，单位为毫米。
- 向右为 `+X`，向上为 `+Y`。
- 两段连杆向 `+X` 完全伸直时，`J1 = 0°`、`J2 = 0°`。
- 关节逆时针方向为正；`J2` 是第二连杆相对第一连杆的夹角。
- 网页仅接受第一、第二象限（`Y ≥ 0`）内的目标；接近最大半径的点击会吸附到 `245.38 mm` 圆周。
- 目标必须同时满足两关节限位。不可达目标返回 `ERR UNREACHABLE` 或 `ERR JOINT_LIMIT`，不会发送位置命令。

## 硬件与接线

### 主机、电机和扩展接口

| 功能 | STM32 引脚 | 外部连接 | 说明 |
| --- | --- | --- | --- |
| 主机串口 TX | `PA9` / USART1_TX | USB-TTL / CH340 RX；或 DX-BT24 RX | 网页控制台和调试命令输出 |
| 主机串口 RX | `PA10` / USART1_RX | USB-TTL / CH340 TX；或 DX-BT24 TX | 命令输入 |
| 肩部电机 TX | `PA2` / USART2_TX | XY-485 `RXD` | XY-485 `A` 接 RMD `485A` |
| 肩部电机 RX | `PA3` / USART2_RX | XY-485 `TXD` | XY-485 `B` 接 RMD `485B` |
| 肘部电机 CAN | `PA12` / CAN_TX、`PA11` / CAN_RX | SN65HVD230 TXD/RXD | CAN 1 Mbps，电机 ID=1 |
| MaixCAM2 TX | `PB10` / USART3_TX | MaixCAM2 UART RX | 3.3 V TTL，`115200 8N1` |
| MaixCAM2 RX | `PB11` / USART3_RX | MaixCAM2 UART TX | 3.3 V TTL，`115200 8N1` |
| 步进脉冲 | `PA0` / TIM2_CH1 | PD42S1 `STP` | 1 kHz、20 µs 低有效脉冲 |
| 步进方向 | `PA1` | PD42S1 `DIR` | 当前约定高电平为上行；若实物方向相反，调整固件常量 |
| 步进使能 | `PA4` | PD42S1 `EN` | 低电平使能，运动停止后失能 |
| 步进限位预留 | `PA5` / `PA6` | 下 / 上 NC 限位开关 | 当前固件默认禁用；启用后低电平视为触发或断线 |
| 末端电磁铁 | `PB5` | MOSFET / 继电器驱动输入 | 高电平吸附，默认低电平 |
| 腕部舵机 PWM | `PA8` / TIM1_CH1 | 270°位置舵机信号线 | 上电输出 `1500 μs`，自动回到 `135°` |
| 预留 I²C | `PB6` / `PB7` | 视觉模块 I²C SCL / SDA | 当前未被固件占用 |

肩部 RMD 与肘部 MS4005 的地址均为 `1`，因位于不同总线不会冲突。肩部必须经过 XY-485，不能将 RMD 的 `485A/485B` 直接接到 STM32；肘部必须经过 SN65HVD230，不能将 CANH/CANL 直接接到 STM32。两只收发器的逻辑侧均按 **3.3 V** 连接。

### 肩部 RMD-S-5005 RS485 接线

| XY-485 | STM32 / RMD |
| --- | --- |
| `VCC` | STM32 `3.3 V` |
| `GND` | STM32 `GND`，并与通信地可靠连接 |
| `RXD` | `PA2 / USART2_TX` |
| `TXD` | `PA3 / USART2_RX` |
| `A` | RMD `485A` |
| `B` | RMD `485B` |

RMD 资料采用 RS485 V1.62 帧格式：`0x3E | CMD | ID | DATA_LENGTH | HEADER_SUM | DATA... | DATA_SUM`。固件读取 `0x92` 多圈角度和 `0x94` 单圈角度，位置控制使用 `0xA4` 多圈位置闭环，失能使用 `0x80`，运行恢复使用 `0x88`。`AUX1/AUX2` 不参与通信，保持悬空。当前肩部实机稳定参数为 `ANGLE_KP=40`、`ANGLE_KI=0`、`SPEED_KP=20`、`SPEED_KI=5`、`IQ_KP=0`、`IQ_KI=0`。

### 步进升降与腕部扩展

PD42S1 的 TTL 光耦版按**共阳、低有效**接线：`COM → 3.3 V`，`PA0 → STEP`，`PA1 → DIR`，`PA4 → EN`，并将驱动器 `GND` 与 MCU 公共地相连。当前无外接限位，`PA5/PA6` 未启用。丝杆导程 `4 mm`、行程 `50 mm`、16 细分时，全行程为 `40000` 脉冲（`800 pulses/mm`）；自动范围为 `13600～40000` 脉冲，对应从最高点下降 `33 mm`，最低自动位置距物理最低端保留 `17 mm`。固件采用起止 `1 kHz`、中段 `8 kHz`、`750 ms` 线性加减速。每次上电后必须在失能状态人工置于最高点并执行 `LIFT REFERENCE TOP`；端点互锁后，最高点只能执行 `LIFT GO BOTTOM`，安全最低点只能执行 `LIFT GO TOP`。任何 `STOP` / `DISABLE` 会清除该参考。

肘部 MS4005 V3 通过 `SN65HVD230` 接入：`PA12 → TXD/D`、`PA11 ← RXD/R`、收发器 `CANH/CANL → 电机 H/L`。CAN 信号需要公共地，并且整条总线只在两端保留两个 `120 Ω` 终端电阻。`PB10/PB11` 已从旧肘部 TTL 串口释放，当前专用于 MaixCAM2 视觉任务 UART。

### 电源与电磁铁驱动

- 电机使用独立 `8～15 V` 电源链路；不得由 STM32 的 `5 V` 或 `3.3 V` 引脚供电。
- STM32、USB-TTL、肩部电机、肘部电机、舵机/步进驱动、电磁铁、MaixCAM2 和 CAN/RS485 收发器必须共地。
- 电磁铁线圈**不得直接接 `PB5`**。推荐低边 N-MOSFET：`PB5 → 100 Ω → Gate`、Gate 对地 `10 kΩ` 下拉、线圈并反向续流二极管。
- 大电流回路应在电源附近闭合，避免电机或线圈电流经过 MCU/串口地线。

更多扩展板接口、连接器针脚和布线建议见 [`docs/expansion-board-pinout.md`](docs/expansion-board-pinout.md)。

## 构建、烧录与测试

### 前置条件

- Windows 10/11；
- STM32CubeIDE 1.17（默认路径：`C:\ST\STM32CubeIDE_1.17.0\STM32CubeIDE`）；
- ST-Link（烧录时）；
- Node.js（网页测试和本地页面服务）；
- Chrome 或 Edge（Web Serial；网页也保留可选的 Web Bluetooth 连接实现）。

### 构建固件

```powershell
pwsh -NoProfile -File tools\build_cubeide.ps1 -Configuration Release
```

构建产物位于 `build\cubeide\Release\`：

```text
ArmController.elf
ArmController.hex
ArmController.bin
```

### ST-Link 烧录

确认 ST-Link 已连接、目标板供电正常后执行：

```powershell
pwsh -NoProfile -File tools\flash_stlink.ps1
```

脚本会通过 STM32CubeProgrammer 执行 SWD 写入、校验和复位。

### 自动化验证

```powershell
pwsh -NoProfile -File tools\run_host_tests.ps1
pwsh -NoProfile -File tools\run_web_tests.ps1
pwsh -NoProfile -File tools\build_cubeide.ps1 -Configuration Release
```

## 网页控制台

双击根目录的 `start_ui.bat`，浏览器会打开 `http://localhost:8765`。

使用流程：

1. 推荐使用 USB-TTL / CH340；关闭 STM32CubeIDE、串口助手和其他可能占用该串口的程序；
2. 点击“连接 USB 串口”选择接在 `PA9/PA10` 的 CH340 端口；若已独立配置并验证 DX-BT24，也可使用页面中的蓝牙连接；
3. 确认页面出现 `STATUS ...`，并在机械臂失能、人工摆直后完成零位标定；
4. 点击“使能”，等待 `OK ENABLED`；
5. 在工作空间点击目标点，检查浮动面板中的坐标和预计关节角，再点击“确认前往”；
6. 结束运动后点击“失能”；需要时使用“整体升降”或“末端电磁铁”卡片。

页面不显示调试接口。页面已连接串口时，可由本机 PowerShell 将单行命令交给页面串口队列，避免抢占 COM 口：

```powershell
tools\arm_debug.ps1 -State
tools\arm_debug.ps1 -Command 'STATUS'
tools\arm_debug.ps1 -Command 'DISABLE'
tools\arm_debug.ps1 -Events -After 0
```

该调试桥只监听 `localhost`，启动时使用随机令牌保护；执行 `GOTO`、`ZERO`、`PID SAVE` 等动作命令前仍需自行确认机械安全。

## 主机串口协议

本节描述电脑/网页与 STM32 的**文本协议**，不是肩部 RMD RS485 或肘部 MS4005 CAN 的内部电机协议。

### 传输约定

| 项目 | 约定 |
| --- | --- |
| 物理接口 | USART1：`PA9` TX、`PA10` RX；当前推荐 USB-TTL / CH340 直连。网页保留可选的 DX-BT24 BLE 透明串口连接实现。 |
| 串口格式 | `115200 8N1`，无硬件流控 |
| 编码 | ASCII 文本 |
| 命令结束符 | `LF`、`CR` 或 `CRLF` |
| 大小写 | 不敏感；例如 `status` 和 `STATUS` 等效 |
| 空白符 | 命令词之间可使用一个或多个空格 |
| 回复结束符 | `CRLF` |
| 命令模型 | 一行一条命令；部分操作会先返回“进行中”行，随后异步返回最终状态或错误 |

### 命令一览

| 命令 | 前置条件 | 行为与主要回复 |
| --- | --- | --- |
| `ENABLE` | `DISABLED`，且 `CALIBRATION=TEMPORARY` 或 `SAVED` | 使能两个电机，回复 `OK ENABLING`；收到两路反馈后回复 `OK ENABLED`。未标定时返回 `ERR CALIBRATION_REQUIRED`。 |
| `DISABLE` | 任意 | 失能两个关节、停止升降并保存升降目标，回复 `OK DISABLED`。不会释放电磁铁。 |
| `STOP` | 任意 | 软件急停：失能两个关节、停止升降并保存升降目标，回复 `OK STOPPED`。不会释放电磁铁。 |
| `STATUS` | 任意 | 返回机械臂状态行。 |
| `GOTO <X_MM> <Y_MM>` | `READY` | 计算逆解并发送双关节目标；先返回 `OK MOVING ...`，随后返回 `OK REACHED`、`WARN SETTLED_WITH_ERROR` 或错误。 |
| `ZERO TEMPORARY` | `DISABLED`，且两路机械角反馈有效 | 将当前姿态作为关节零位，仅写入 RAM，回复 `OK CALIBRATION_TEMPORARY`。断电或复位后不保留。 |
| `ZERO SAVE` | `CALIBRATION=TEMPORARY` | 将当前临时零位偏置写入 STM32 Flash，回复 `OK CALIBRATION_SAVED`；以后上电自动恢复。 |
| `ZERO PREPARE` | `DISABLED` | 保留兼容：打开 10 秒确认窗口，回复 `OK ZERO_PENDING`。 |
| `ZERO CONFIRM` | `ZERO_PENDING` 且未超时 | 保留兼容：把当前姿态应用为临时标定，回复 `OK CALIBRATION_TEMPORARY`；不再向电机发送置零/清圈命令。 |
| `PID GET/SET/SAVE ...` | 任意 | 保留旧 F32C 语法兼容性，当前返回 `ERR PID_UNSUPPORTED`。 |
| `MOTOR DIAG SHOULDER PID\|ACCEL\|STATUS` | 维护调试 | 分别读取肩部 RMD PID、加速度或运动状态。 |
| `MOTOR TUNE SHOULDER <ANGLE_KP> <ANGLE_KI> <SPEED_KP> <SPEED_KI> <IQ_KP> <IQ_KI>` | `DISABLED` | 使用 `0x31` 仅写入 RMD RAM，断电后恢复电机原值。 |
| `MOTOR TUNE SAVE SHOULDER <ANGLE_KP> <ANGLE_KI> <SPEED_KP> <SPEED_KI> <IQ_KP> <IQ_KI> CONFIRM` | `DISABLED`，且明确确认参数正确 | 使用 `0x32` 写入 RMD ROM；写入后应再次读取 PID 核对。 |
| `GRAVITY STATUS` | 任意 | 返回当前重力补偿参数、开关和实际已应用的肩部偏置角。 |
| `GRAVITY SET <K1_DEG> <K2_DEG> <MAX_BIAS_DEG> <RAMP_DEG_PER_S> <SIGN>` | `DISABLED` | 在 RAM 写入补偿模型。`K1/K2` 范围 `-12～12°`，最大偏置 `0～8°`，斜坡 `0～20°/s`，方向只能为 `-1` 或 `1`。 |
| `GRAVITY ON` / `GRAVITY OFF` | `DISABLED` | 启用或关闭外层肩部重力补偿；切换、使能、失能和故障时都会把已应用偏置归零，以避免突跳。 |
| `LIFT REFERENCE TOP` | 升降静止 | 将人工放置的最高点记为 `40000` 脉冲，回复 `OK LIFT_REFERENCE_TOP`。 |
| `LIFT GO TOP` | 已确认最高点参考，且处于安全最低点 | 以梯形加减速升至 `40000` 脉冲，回复 `OK LIFT_MOVING TARGET=TOP`。 |
| `LIFT GO BOTTOM` | 已确认最高点参考，且处于最高点 | 以梯形加减速降至 `13600` 脉冲（下降 `33 mm`，距物理最低端 `17 mm`），回复 `OK LIFT_MOVING TARGET=BOTTOM`。 |
| `LIFT STOP` | 任意 | 立即停止脉冲并失能，同时清除人工最高点参考。 |
| `LIFT STATUS` | 任意 | 查询运动、`REFERENCE`、端点标志、当前位置、目标脉冲、实时脉冲频率与限位状态。 |
| `LIFT UP` / `LIFT DOWN` | 调试用途 | 已建立无机械限位的人工参考后会返回 `ERR LIFT_AUTO_TARGET_REQUIRED`，不得绕过两档端点互锁。 |
| `LIFT HEIGHT <MM>` | `MM ≥ 0` | 保留兼容命令，仅记录数值，不驱动机构。 |
| `MAGNET ON` | 任意 | 令 `PB5=1`，电磁铁吸附，返回电磁铁状态行。 |
| `MAGNET OFF` | 任意 | 令 `PB5=0`，电磁铁释放，返回电磁铁状态行。 |
| `MAGNET STATUS` | 任意 | 查询电磁铁状态。 |
| `WRIST ANGLE <0..270>` | 任意 | 设置腕部舵机命令角度，允许一位小数；越界命令被拒绝。 |
| `WRIST CENTER` | 任意 | 将腕部舵机回到 `135°` 中位。 |
| `WRIST STATUS` | 任意 | 返回命令角度、PWM 脉宽和保持状态。 |
| `HELP` | 任意 | 返回固件支持的命令简表。 |

`<X_MM>`、`<Y_MM>` 和 `<MM>` 必须是有限浮点数；腕部角度必须位于 `0°～270°`。

### 状态与成功回复

| 回复 | 含义 |
| --- | --- |
| `ARM READY DISABLED` | 固件启动完成，机械臂默认失能。 |
| `STATUS <STATE> CALIBRATION=<NONE\|TEMPORARY\|SAVED> X=<...> Y=<...> J1=<...> J2=<...> FAULT=<N>` | 机械臂实时状态。`SAVED` 表示可跨上电自动恢复，`TEMPORARY` 仅本次上电有效，`NONE` 时禁止使能。 |
| `OK ENABLING` / `OK ENABLED` | 已开始使能 / 两路角度反馈就绪并完成使能。 |
| `OK MOVING X=<...> Y=<...> J1=<...> J2=<...>` | 已接受目标并开始运动；其中关节角是本次规划结果。 |
| `OK REACHED` | 两关节均进入 `±1°` 容差。 |
| `WARN SETTLED_WITH_ERROR` | 两关节均在 `±3°` 内持续稳定，但未达到 `±1°`；页面应以实时状态为准。 |
| `RMD PID ANGLE_KP=... ANGLE_KI=... SPEED_KP=... SPEED_KI=... IQ_KP=... IQ_KI=...` | 肩部 RMD 当前 PID 六项参数。 |
| `GRAVITY STATUS ENABLED=<0\|1> K1=... K2=... MAX=... RAMP=... SIGN=... BIAS=...` | 肩部外层重力补偿状态；`BIAS` 是目前已按斜坡实际下发到肩部目标的偏置角。 |
| `OK CALIBRATION_TEMPORARY` / `OK CALIBRATION_SAVED` | 临时标定已应用 / 临时偏置已写入 STM32 Flash。 |
| `LIFT STATUS MOTION=<UP\|DOWN\|STOPPED> ACTIVE=<0\|1> REFERENCE=<TOP\|NONE> ENDPOINT=<TOP\|BOTTOM\|UNKNOWN> POSITION_STEPS=<N> TARGET_STEPS=<N> RATE_HZ=<N> LOWER_LIMIT=<0\|1> UPPER_LIMIT=<0\|1> HEIGHT_MM=<N\|NA>` | 升降状态。自动模式仅在 `TOP` 与安全最低点 `BOTTOM=13600` 脉冲之间切换；`UNKNOWN` 表示未参考或正在运行。 |
| `MAGNET STATUS ACTIVE=<0\|1>` | 电磁铁状态；`1` 为 `PB5` 高电平吸附，`0` 为低电平释放。 |
| `WRIST STATUS ANGLE=<...> PULSE_US=<N> HOLDING=1` | 腕部舵机当前命令角度、PWM 脉宽和持续保持标志。 |

### 错误回复与处理

| 错误 | 含义与建议 |
| --- | --- |
| `ERR NOT_ENABLED` | 在未到 `READY` 状态时发送了 `GOTO`；先执行 `ENABLE` 并等待 `OK ENABLED`。 |
| `ERR BUSY` | 当前已经在执行运动；等待 `OK REACHED` / `WARN ...`，或使用 `STOP`。 |
| `ERR UNREACHABLE` | 坐标超出两连杆最大/最小半径。 |
| `ERR JOINT_LIMIT` | 坐标虽有逆解，但超过当前肩/肘关节限位。 |
| `ERR FEEDBACK_TIMEOUT` | 任一电机连续约 300 ms 没有有效角度反馈；固件会同时失能两个电机。检查电机电源、RS485/CAN 收发器、公共地和线束。 |
| `ERR MOTION_TIMEOUT` | 目标在 10 s 内未进入允许完成范围；检查负载、PID、机械干涉和目标是否过于接近限位。 |
| `ERR MOTOR_IO` | 电机命令发送或控制链路失败。检查供电、串口连接和电机状态。 |
| `ERR PID_UNSUPPORTED` | 旧 F32C `PID GET/SET/SAVE` 语法不适用于当前电机。 |
| `ERR PID_REQUIRES_DISABLED` / `ERR GRAVITY_REQUIRES_DISABLED` | 为避免运行中突跳，先失能机械臂再修改 PID 或重力补偿。 |
| `ERR GRAVITY_PARAMETER_RANGE` | 检查 `GRAVITY SET` 的增益、限幅、斜坡和方向范围。 |
| `ERR LIFT_INVALID_HEIGHT` | `LIFT HEIGHT` 参数不是非负有限数字。 |
| `ERR LIFT_REFERENCE_REQUIRED` | 尚未确认人工最高点参考；失能后将机构放到最高点，再执行 `LIFT REFERENCE TOP`。 |
| `ERR LIFT_ENDPOINT_REQUIRED` / `ERR LIFT_AUTO_TARGET_REQUIRED` | 当前不在已知顶/底端点，或试图绕过两档自动互锁；重新建立顶部参考。 |
| `ERR LIFT_LIMIT_ACTIVE` / `ERR LIFT_LIMIT_FAULT` | 仅在启用机械限位后出现：目标方向限位已触发，或上下限状态冲突。 |
| `ERR INVALID_COMMAND` | 命令语法不符合本协议。 |

## A4 纸坐标标定与 MaixCAM2

### 网页四点标定

1. 完成有效关节零位标定；
2. 保持机械臂失能，确认人工转动两关节时网页姿态实时更新；
3. 点击「开始四点标定」；
4. 手动将末端依次对准横放 A4 纸的 `LB → RB → RT → LT`，每到一点点击「记录当前点」；
5. 检查 `scale`、旋转角、RMS 和最大残差；
6. 点击「保存到 Flash」；
7. 使能机械臂，并在升降位于顶部、电磁铁关闭时验证中心与四角。

保存条件：`scale=0.90～1.10`、RMS 不超过 `3 mm`、最大残差不超过 `5 mm`。重新标定关节零位或修改连杆长度后，A4 标定会变为 `STALE`，必须重新采集。

### PAPER 主机命令

```text
PAPER CALIBRATION START
PAPER CAPTURE LB
PAPER CAPTURE RB
PAPER CAPTURE RT
PAPER CAPTURE LT
PAPER CALIBRATION STATUS
PAPER CALIBRATION SAVE
PAPER CALIBRATION CLEAR
PAPER GOTO <X_MM> <Y_MM>
```

### MaixCAM2 专用 UART

```text
STM32 PB10 / USART3_TX → MaixCAM2 RX
STM32 PB11 / USART3_RX ← MaixCAM2 TX
STM32 GND              ↔ MaixCAM2 GND
115200 8N1，3.3 V TTL
```

任务帧：

```text
$TASK,<SEQ>,<SX>,<SY>,<TX>,<TY>,<ROT>*<CRC16>\r\n
```

完整帧格式、CRC16 参考代码、状态机、错误码和幂等规则见 [`docs/maixcam2-arm-protocol.md`](docs/maixcam2-arm-protocol.md)。

## 首次启机与零位标定

1. 检查供电、共地、TX/RX 交叉和机械限位，首次测试移除末端负载；
2. 构建并烧录固件；
3. 打开网页，连接 CH340，确认启动行 `ARM READY DISABLED`；
4. 保持失能，人工将两段连杆沿 `+X` 方向摆直；
5. 首次使用或机械传动关系改变后，发送 `ZERO TEMPORARY`；确认姿态正确后发送 `ZERO SAVE`；
6. 后续上电等待 `STATUS ... CALIBRATION=SAVED`，确认页面姿态与实物一致后，发送 `ENABLE` 并等待 `OK ENABLED`；
7. 用小范围、低风险目标开始测试，再逐步扩大工作空间；
8. 结束后发送 `DISABLE`；出现异常时优先物理断电。

## 故障排查

### 肩部经过特定姿态后 `J1` 不再更新

这通常不是逆解问题，而是肩部反馈链路在该姿态下接触不良。系统会在连续约 300 ms 未收到有效反馈后报告 `ERR FEEDBACK_TIMEOUT` 并同时失能，属于预期保护行为。

在断电条件下重点检查：

1. 肩部 RMD 到 XY-485 的 `485A/485B` 与 XY-485 到 STM32 `PA2/PA3` 的线束；
2. 肩部接口 GND 和所有设备公共地；
3. 线束经过第一、第二象限交界时是否被拉紧、夹住或折弯；
4. 电机供电插头是否在该姿态受力、指示灯是否异常。

不要先把反馈超时简单调大，否则会掩盖失去角度反馈后的安全风险。

## 目录说明

| 路径 | 内容 |
| --- | --- |
| `firmware/App` | 运动学、控制状态机、命令解析、纸面标定、Maix 协议、自动抓取、升降与持久化逻辑 |
| `firmware/BSP` | USART、CAN、RS485 电机、MaixCAM2 UART、Flash、步进、电磁铁与腕部舵机硬件 BSP |
| `firmware/Core` | `main`、中断和 STM32 启动文件 |
| `web` | Web Serial / Web Bluetooth 控制台、工作空间绘制和本机调试桥客户端 |
| `tools` | 构建、烧录、测试和网页服务脚本 |
| `tests` | C 主机单元测试和网页测试 |
| `docs/expansion-board-pinout.md` | 扩展板引脚、连接器和布线建议 |
| `docs/bringup-checklist.md` | 实机上电与验收检查清单 |
| `docs/maixcam2-arm-protocol.md` | MaixCAM2 UART 帧、CRC16、状态机和联调约定 |

## 电机资料

RMD-S-5005 RS485 V1.62 协议资料位于本机目录 `E:\RMD-S-5005_RS485_Protocol_Package`，不纳入仓库版本控制。

RMD-S-5005 RS485 资料位于 `E:\RMD-S-5005_RS485_Protocol_Package`，MS4005 V3 CAN 资料位于 `C:\Users\znong\Downloads\MS电机说明书..V2`；这些本机资料目录不纳入仓库版本控制。

升降步进资料位于本机目录 `E:\机械臂\【正点原子】PD42S1步进电机闭环驱动器`，同样不纳入本仓库版本控制。MS4005 的 CAN 协议和接线说明应在腕部功能开始实现前与实物版本逐项核对。
