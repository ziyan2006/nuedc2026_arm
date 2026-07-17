# STM32F103 二自由度机械臂

本项目使用 `STM32F103C8T6` 控制两台 WHEELTEC F32C 无刷电机，构建二关节平面机械臂。第一阶段目标是通过电脑串口输入末端坐标 `(X, Y)`，由 STM32 完成逆运动学计算、安全检查和双关节位置控制。

当前仓库已完成首版离线实现，包括 F32C 协议、二维运动学、命令解析、控制状态机、三路串口 BSP、Keil 工程和 STM32CubeIDE 官方 GNU 工具链构建配置。实机操作前请先阅读启动检查单：

- `docs/superpowers/specs/2026-07-17-f103-2d-arm-design.md`
- `docs/bringup-checklist.md`

## 系统参数

| 参数 | 数值 |
| --- | --- |
| 主控制器 | STM32F103C8T6 |
| 电机 | 2 × WHEELTEC F32C |
| 第一连杆长度 `L1` | 151.94 mm |
| 第二连杆长度 `L2` | 151.94 mm |
| 理论最大工作半径 | 303.88 mm |
| 肩关节范围 `θ1` | -90° ～ +90° |
| 肘关节范围 `θ2` | -150° ～ +150° |
| 首版负载 | 空载 |
| 电机通信 | TTL 3.3 V，115200 8N1 |
| 控制方式 | 末端坐标控制、关节空间点到点运动 |

## 坐标系

- 肩关节轴心为原点 `(0, 0)`。
- 水平向右为 `+X`，机械臂平面内向上为 `+Y`。
- 两段连杆向 `+X` 方向伸直时，`θ1 = 0°`、`θ2 = 0°`。
- 关节逆时针旋转为正角度。
- `θ2` 表示第二连杆相对第一连杆的夹角。

## 串口分配

项目采用双电机独立串口架构：

| 接口 | STM32 引脚 | 用途 |
| --- | --- | --- |
| USART1 | PA9 / PA10 | 电脑命令与状态输出 |
| USART2 | PA2 / PA3 | 肩关节 F32C |
| USART3 | PB10 / PB11 | 肘关节 F32C |

两台电机分别占用独立串口，因此可以同时保留出厂默认地址 `ID=2`。F32C 的使能、模式、速度和位置帧之间必须保留短暂间隔；连续无间隔发送可能导致模式帧丢失，使位置控制误以速度模式运行。

两个电机使用独立的 `8～15 V` 电源链路。STM32、USB-TTL 和两个电机必须共地，电机不能由 STM32 的 `5 V` 或 `3.3 V` 引脚供电。

## 规划命令

所有命令使用 ASCII 文本并以换行结束，坐标单位为毫米。

```text
ENABLE
DISABLE
GOTO 200 80
STATUS
STOP
ZERO PREPARE
ZERO CONFIRM
HELP
```

典型响应：

```text
OK ENABLED
OK MOVING X=200.0 Y=80.0 J1=-18.45 J2=92.37
OK REACHED
STATUS READY X=200.1 Y=79.8 J1=-18.4 J2=92.3
ERR UNREACHABLE
ERR JOINT_LIMIT
ERR MOTOR1_TIMEOUT
ERR MOTOR2_TIMEOUT
ERR NOT_ENABLED
ERR INVALID_COMMAND
```

## 软件模块

- `f32c_motor`：F32C 协议组帧、BCC 校验、使能、模式、位置命令和反馈解析。
- `arm_kinematics`：正运动学、逆运动学、工作空间检查和双解计算。
- `arm_config`：连杆长度、关节限位、电机方向和零点参数。
- `arm_motion`：逆解选择、双关节命令调度和到位判断。
- `command_parser`：电脑串口文本命令解析与响应。
- `arm_safety`：通信超时、运动超时、关节超限和急停状态。
- `main`：硬件初始化、周期调度和系统状态机。

## 工程与验证

Keil 工程：

```text
firmware/MDK-ARM/ArmController.uvprojx
```

如果需要重新生成 Keil 工程文件：

```powershell
python tools/generate_keil_project.py
```

使用 STM32CubeIDE 1.17 自带 GCC 完整编译、链接并生成 `ELF/HEX/BIN`：

```powershell
pwsh -NoProfile -File tools/build_cubeide.ps1 -Configuration Release
```

默认输出目录为 `build/cubeide/Release/`。GNU 启动文件和 64 KB Flash、20 KB RAM 链接脚本位于 `firmware/STM32CubeIDE/`。

通过 CubeIDE 自带 STM32 Programmer 和 ST-Link 烧录：

```powershell
pwsh -NoProfile -File tools/flash_stlink.ps1
```

运行全部主机单元测试：

```powershell
pwsh -NoProfile -File tools/run_host_tests.ps1
```

使用 ARM GNU Toolchain 编译检查全部固件 C 源文件：

```powershell
pwsh -NoProfile -File tools/check_firmware_compile.ps1
```

主机测试覆盖协议帧、BCC、正逆运动学、命令解析、控制状态机、零位流程和反馈超时。ARM 对象编译检查不能替代完整链接和实机测试；`build_cubeide.ps1` 会执行完整固件链接并报告 Flash/RAM 占用。

运行 Web 控制台单元测试和本地服务器冒烟测试：

```powershell
pwsh -NoProfile -File tools/run_web_tests.ps1
pwsh -NoProfile -File tests/web/start-ui-smoke.ps1
```

## Web 串口控制台

### 环境要求

- Windows 10/11；
- 桌面版 Google Chrome 或 Microsoft Edge；
- CH340 已连接 STM32 的 USART1，当前设备通常为 `COM11`；
- 串口未被 STM32CubeIDE、串口助手或其他程序占用。

### 一键启动

双击仓库根目录的 `start_ui.bat`。脚本会启动本地页面 `http://localhost:8765` 并打开默认浏览器。最小化的 `Arm UI Server` PowerShell 窗口是本地服务进程，关闭该窗口即可停止页面服务。

进入页面后：

1. 点击“连接串口”；
2. 在浏览器弹窗中选择 CH340 对应端口；
3. 确认页面收到 `STATUS`，再点击“使能”；
4. 在工作区点击目标点，检查目标坐标和预计关节姿态；
5. 点击“确认前往”后才会发送 `GOTO X Y`；
6. 测试结束点击“失能”。

页面会以 STM32 返回的 `J1/J2/X/Y` 绘制实际姿态。红色虚线只表示待确认目标，不代表电机已经到达。连接中断、状态过期、控制器运动中或 `FAULT != 0` 时，页面会禁止发送新的目标。

“零位标定”会把当前伸直姿态定义为机械零位，不是自动回到零位。只有确认机械臂已人工摆正、静止且周围安全时，才依次执行“准备标定”和“确认标定”。

网页中的 STOP 是软件急停，不能替代电机电源侧的物理断电装置。首次测试必须保持空载，并确保能够立即切断电机电源。

## 首次操作

1. 运行 `tools/build_cubeide.ps1` 编译固件，再运行 `tools/flash_stlink.ps1` 通过 SWD 烧录；也可以使用 Keil 工程。
2. 电脑串口连接 USART1，设置为 `115200 8N1`。
3. 上电后确认收到 `ARM READY DISABLED`。
4. 发送 `ENABLE`，等待 `OK ENABLED`。
5. 将两段连杆沿 `+X` 方向伸直，发送 `ZERO PREPARE`，然后在 10 秒内发送 `ZERO CONFIRM`。
6. 收到 `OK ZEROED` 后先执行 `GOTO 280 0`，再逐步扩大运动范围。
7. 任何异常立即发送 `STOP`，必要时直接切断电机电源。

## 默认控制参数

- F32C 多圈位置模式，启用内部 T 型轨迹规划。
- 默认关节速度：`5 RPM`，约为 `30°/s`。
- 控制与反馈调度周期：`10 ms`。
- 单路电机反馈超时：`200 ms`。
- 单次运动超时：`10 s`。
- 关节到位容差：`1.0°`。
- 协议目标角度精度：`0.1°`。

## 安全约束

- 系统上电默认失能，收到 `ENABLE` 后才能运动。
- 坐标不可达、逆解无效或关节超限时不发送位置命令。
- 任一电机通信超时或运动超时后，同时失能两个关节。
- 运动期间收到新的 `GOTO` 时返回 `ERR BUSY`。
- `STOP` 和 `DISABLE` 立即终止当前任务并失能两个电机。
- 零位标定仅允许在机械臂静止且系统空闲时执行，并同时设置单圈零点、清零多圈累计转角。

## 电机资料

F32C 厂商资料位于本机目录 `E:\无刷电机`，主要包括：

- F32C 电机与二自由度云台使用手册；
- STM32F103 速度闭环和位置闭环例程；
- 串口控制协议与上位机工具；
- 电机固件、原理图和三维模型。

厂商资料不纳入本仓库版本控制，本项目只维护机械臂控制代码、配置和文档。

## 已实现顺序

1. 移植并验证单路 F32C 位置控制协议。
2. 建立 USART2、USART3 独立电机驱动实例。
3. 实现正逆运动学及桌面测试。
4. 实现电脑命令解析和系统状态机。
5. 加入关节限位、通信超时和双电机联动停机。
6. 完成零位标定与空载实机验收。

## 使用提醒

首次上电调试时应拆除末端工具、降低电机速度并预留急停操作。执行零位标定前，必须确认两段连杆已沿 `+X` 方向伸直，且运动范围内没有人员或障碍物。
