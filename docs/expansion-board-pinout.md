# 二自由度机械臂扩展板引脚与接口清单

> 适用版本：`codex/stepper-lift` 当前正式固件。肩部为 RMD-S-5005 RS485，肘部为 MS4005 V3 CAN，另包含 PD42S1 步进升降、270°腕部舵机、末端电磁铁、USB-TTL 主机串口和 MaixCAM2 专用 UART。

## 1. MCU 引脚分配

| MCU 引脚 | 外设 | 方向（相对 MCU） | 网络名建议 | 连接对象 |
| --- | --- | --- | --- | --- |
| `PA9` | USART1_TX | 输出 | `HOST_TX_3V3` | USB-TTL / CH340 的 RX |
| `PA10` | USART1_RX | 输入 | `HOST_RX_3V3` | USB-TTL / CH340 的 TX |
| `PA2` | USART2_TX | 输出 | `RMD_UART_TX` | XY-485 的 RXD |
| `PA3` | USART2_RX | 输入 | `RMD_UART_RX` | XY-485 的 TXD |
| `PA12` | CAN1_TX | 输出 | `ELBOW_CAN_TX` | SN65HVD230 的 D/TXD |
| `PA11` | CAN1_RX | 输入 | `ELBOW_CAN_RX` | SN65HVD230 的 R/RXD |
| `PB10` | USART3_TX | 输出 | `VISION_TX_3V3` | MaixCAM2 的 UART RX |
| `PB11` | USART3_RX | 输入 | `VISION_RX_3V3` | MaixCAM2 的 UART TX |
| `PA0` | TIM2_CH1 | 输出 | `LIFT_STEP` | PD42S1 的 Step/STP |
| `PA1` | GPIO | 输出 | `LIFT_DIR` | PD42S1 的 Dir |
| `PA4` | GPIO | 输出 | `LIFT_EN` | PD42S1 的 En |
| `PA5` | GPIO | 输入预留 | `LIFT_LOW_LIMIT` | 下限位开关；当前固件默认禁用 |
| `PA6` | GPIO | 输入预留 | `LIFT_HIGH_LIMIT` | 上限位开关；当前固件默认禁用 |
| `PA8` | TIM1_CH1 | 输出 | `WRIST_SERVO_PWM` | 270°腕部舵机信号线 |
| `PB5` | GPIO | 输出 | `MAGNET_EN` | 电磁铁 MOSFET/继电器控制端 |
| `PB6` | I2C1_SCL 预留 | 双向 | `VISION_I2C_SCL` | 后续 I²C 扩展；当前未初始化 |
| `PB7` | I2C1_SDA 预留 | 双向 | `VISION_I2C_SDA` | 后续 I²C 扩展；当前未初始化 |
| `PA13` | SWDIO | 双向 | `SWDIO` | ST-Link |
| `PA14` | SWCLK | 输入 | `SWCLK` | ST-Link |

通信参数：

- 主机 USART1：`115200 8N1`，3.3 V TTL；
- 肩部 USART2：`115200 8N1`，通过 XY-485 转 RS485；
- 肘部 CAN1：`1 Mbps`，通过 SN65HVD230；
- MaixCAM2 USART3：`115200 8N1`，3.3 V TTL。

## 2. 推荐连接器

### 主机串口 `J_HOST`

| 建议针序 | 网络名 | 说明 |
| --- | --- | --- |
| 1 | `GND` | 与 STM32、USB-TTL 和所有外设公共地 |
| 2 | `HOST_RX_3V3` | 接 USB-TTL TX |
| 3 | `HOST_TX_3V3` | 接 USB-TTL RX |
| 4 | `3V3` | 可选逻辑参考，不用于外设功率供电 |

### 肩部 RS485 `J_RMD_RS485`

STM32 与 XY-485 逻辑侧：

| XY-485 | 扩展板连接 |
| --- | --- |
| `VCC` | `3V3` |
| `GND` | `GND` |
| `RXD` | `PA2 / RMD_UART_TX` |
| `TXD` | `PA3 / RMD_UART_RX` |

XY-485 与 RMD-S-5005 总线侧：

| XY-485 | RMD-S-5005 |
| --- | --- |
| `A` | `485A` |
| `B` | `485B` |
| `GND` | 信号地/公共地 |

RMD 地址为 `1`，`AUX1/AUX2` 不参与当前协议，保持悬空。若无回包，先检查 XY-485 的 `TXD/RXD` 是否与 PCB 网络定义一致，再检查 A/B；不要在通电状态反复插拔。

### 肘部 CAN `J_ELBOW_CAN`

| SN65HVD230 | 扩展板连接或电机连接 |
| --- | --- |
| `VCC` | `3V3` |
| `GND` | `GND` |
| `D/TXD` | `PA12 / ELBOW_CAN_TX` |
| `R/RXD` | `PA11 / ELBOW_CAN_RX` |
| `CANH` | MS4005 V3 `H` |
| `CANL` | MS4005 V3 `L` |

MS4005 V3 的 CAN ID 为 `1`。总线两端各保留一个 `120 Ω` 终端电阻，断电测量 CANH 与 CANL 应约为 `60 Ω`；不要把 CANH/CANL 直接连接到 STM32。

### MaixCAM2 `J_VISION_UART`

| 建议针序 | 网络名 | MaixCAM2 |
| --- | --- | --- |
| 1 | `GND` | GND |
| 2 | `VISION_RX_3V3` | UART TX |
| 3 | `VISION_TX_3V3` | UART RX |
| 4 | `3V3_REF` | 仅逻辑电平参考，可不连接 |

该接口只传输 A4 坐标任务协议。MaixCAM2 必须由符合其要求的独立电源供电，扩展板上的 `3V3_REF` 不作为其主电源。

### 步进升降 `J_LIFT`

PD42S1 TTL 光耦版采用共阳、低有效接线：

| PD42S1 | 扩展板连接 |
| --- | --- |
| `V+` | 驱动器规定的功率电源正极 |
| `GND` | 功率地，并与 STM32 公共地 |
| `COM` | `3V3` |
| `Step` | `PA0 / LIFT_STEP` |
| `Dir` | `PA1 / LIFT_DIR` |
| `En` | `PA4 / LIFT_EN` |
| `Lim` | 当前不接；后续限位方案确定后再接入 |
| `T/A/H`、`RBL` | 按驱动器手册配置，当前固件不控制 |

当前机构行程 `50 mm`、丝杆导程 `4 mm`、16 细分，对应 `800 pulses/mm`。固件以最高点 `40000` 脉冲为人工参考，安全最低点为 `13600` 脉冲，即自动下降行程为 `33 mm`，离物理最低端保留 `17 mm`。

### 腕部舵机 `J_WRIST`

| 建议针序 | 网络名 | 说明 |
| --- | --- | --- |
| 1 | `SERVO_GND` | 与 STM32 共地 |
| 2 | `SERVO_5V` | 独立稳定的 5～6 V 电源 |
| 3 | `WRIST_SERVO_PWM` | `PA8 / TIM1_CH1`，50 Hz PWM |

舵机电源旁建议布置 `470～1000 µF` 电解电容和 `0.1 µF` 陶瓷电容。不要从 STM32 开发板的 5 V 小电流路径直接给舵机供电。

### 电磁铁 `J_MAGNET`

`PB5` 只能驱动开关器件，不能直接驱动线圈。推荐 N-MOS 低边方案：

- `PB5 → 100 Ω → MOSFET Gate`；
- Gate 使用 `10 kΩ` 下拉；
- 电磁铁线圈并联反向续流二极管；
- 线圈使用独立功率电源；
- 功率地与 STM32 地采用合理的单点汇接或粗线回流。

## 3. 下载、启动与保留资源

### SWD `J_SWD`

推荐 2×3 调试座：`3V3`、`SWDIO (PA13)`、`SWCLK (PA14)`、`NRST`、`GND`、`GND`。

### 启动与时钟

- `BOOT0` 使用 `10 kΩ` 下拉到 GND，并提供跳帽或测试点；
- `NRST` 接复位按键并引至 SWD；
- 裸片设计中 `PD0/PD1` 保留给外部 8 MHz 晶振；
- 当前固件未释放完整 JTAG，`PA15/PB3/PB4` 不要连接到必须正常工作的外设；
- 板载 LED 常用 `PC13`，如保留调试灯应避免与其他负载冲突。

## 4. 电源与 PCB 布线

- 电机、步进驱动、舵机、电磁铁和 MaixCAM2 按各自额定电压独立供电；STM32 仅提供逻辑信号；
- 所有逻辑接口必须共地，但大电流回路不要串过 STM32 地线；
- CANH/CANL 成对并行、等长并远离电机相线和步进脉冲线；
- RS485 A/B 成对布线，接口旁预留终端与偏置焊盘，但只按实际总线拓扑装配；
- 舵机、电磁铁和步进驱动电源入口就近放置储能与去耦；
- 串口和外部连接器可预留小电容/串联电阻/ESD 器件焊盘，首板按信号完整性测试选择是否装配；
- 所有连接器在丝印同时标明信号名和方向，例如 `MCU_TX → MODULE_RX`，不要只标 `TX/RX`。

## 5. 设计检查清单

- [ ] USART1、USART2、USART3 的 TX/RX 均按交叉关系检查；
- [ ] XY-485 逻辑侧按 3.3 V 使用，A/B 接到 RMD 对应端子；
- [ ] CAN 收发器为 3.3 V 型，CANH/CANL 断电测量约 `60 Ω`；
- [ ] MaixCAM2 UART 与 STM32 共地，且没有接入 5 V 逻辑；
- [ ] PD42S1 的 `COM/Step/Dir/En` 与共阳低有效逻辑一致；
- [ ] 腕部舵机和电磁铁均有独立功率供电与足够去耦；
- [ ] 电磁铁驱动带续流二极管，`PB5` 不直接接线圈；
- [ ] 保留 SWD、NRST、BOOT0 和必要测试点；
- [ ] 未使用的外部接口有明确上拉、下拉或悬空策略；
- [ ] 首次上电按主机、通信模块、执行器分阶段验证。

## 6. 相关文档

- [`../README.md`](../README.md)：系统参数、构建烧录和主机串口命令；
- [`maixcam2-arm-protocol.md`](maixcam2-arm-protocol.md)：MaixCAM2 UART 帧、CRC16、状态机和错误码；
- [`bringup-checklist.md`](bringup-checklist.md)：实机上电检查和验收流程。
