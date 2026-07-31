# MaixCAM2 与 STM32 机械臂通信协议

本文档定义 MaixCAM2 与 STM32F103 机械臂控制器之间的 UART 协议。视觉侧负责识别碎片并输出 A4 纸坐标；STM32 负责坐标映射、运动规划、抓取放置和安全保护。

## 1. 接线与串口参数

| 信号 | STM32F103 | MaixCAM2 | 说明 |
| --- | --- | --- | --- |
| STM32 TX | `PB10 / USART3_TX` | UART RX | 3.3 V TTL |
| STM32 RX | `PB11 / USART3_RX` | UART TX | 3.3 V TTL |
| 公共地 | `GND` | `GND` | 必须可靠共地 |

串口固定为 `115200 8N1`，不使用硬件流控。MaixCAM2 不得向 STM32 输入 5 V 逻辑电平。

## 2. A4 纸坐标系

A4 纸横放，单位为毫米：

```text
LT (0, 210) ---------------- RT (297, 210)
     |                              |
     |                              |
LB (0, 0) ------------------- RB (297, 0)
```

- `+X` 沿长边向右；
- `+Y` 沿短边向上；
- 源点和目标点均表示碎片中心；
- `ROT` 表示碎片需要转动的相对角度，逆时针为正；
- 视觉侧只发送纸面坐标，不发送机械臂关节角或像素坐标。

## 3. 帧格式

所有帧均为 ASCII：

```text
$<PAYLOAD>*<CRC16>\r\n
```

- `CRC16` 使用 CRC16-CCITT-FALSE；
- 初值 `0xFFFF`，多项式 `0x1021`，不反射，结果不异或；
- CRC 范围为 `$` 后、`*` 前的全部 ASCII 字节；
- CRC 使用 4 位大写十六进制；
- 标准测试向量：`123456789 → 0x29B1`。

### 3.1 CRC 参考代码

```python
def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for value in data:
        crc ^= value << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def make_frame(payload: str) -> bytes:
    crc = crc16_ccitt_false(payload.encode("ascii"))
    return f"${payload}*{crc:04X}\r\n".encode("ascii")
```

## 4. MaixCAM2 → STM32

### 4.1 显式使能

```text
$ARM,<SEQ>*<CRC16>\r\n
```

STM32 回复 `ACK`，关节电机完成使能并保持当前位置后回复 `READY`。上电默认失能，发送 `TASK` 不会隐式使能。

### 4.2 失能

```text
$DISARM,<SEQ>*<CRC16>\r\n
```

任务执行期间返回 `BUSY`。失能不会自动关闭电磁铁。

### 4.3 停止

```text
$STOP,<SEQ>*<CRC16>\r\n
```

立即停止关节和升降运动。若电磁铁已经吸附，STM32 保持吸附，避免异常掉落碎片。

### 4.4 查询状态

```text
$STATUS,<SEQ>*<CRC16>\r\n
```

STM32 返回当前 `STATE`。

### 4.5 抓取放置任务

```text
$TASK,<SEQ>,<SX>,<SY>,<TX>,<TY>,<ROT>*<CRC16>\r\n
```

示例 Payload：

```text
TASK,1,35.0,40.0,210.0,150.0,-90.0
```

字段：

| 字段 | 类型 | 单位 | 说明 |
| --- | --- | --- | --- |
| `SEQ` | `uint16` | - | 任务序号，用于幂等重发 |
| `SX` / `SY` | 有限浮点数 | mm | 碎片中心纸面坐标 |
| `TX` / `TY` | 有限浮点数 | mm | 目标中心纸面坐标 |
| `ROT` | 有限浮点数 | ° | 相对旋转角，STM32 规范化到 `-180°～180°` |

## 5. STM32 → MaixCAM2

```text
$ACK,<SEQ>*<CRC16>\r\n
$READY,<SEQ>*<CRC16>\r\n
$STATE,<SEQ>,<STATE>*<CRC16>\r\n
$DONE,<SEQ>,OK*<CRC16>\r\n
$ERR,<SEQ>,<ERROR_CODE>*<CRC16>\r\n
```

任务状态：

- `MOVING_SOURCE`
- `PICKING`
- `LIFTING`
- `MOVING_TARGET`
- `ROTATING`
- `PLACING`
- `RETURNING`
- `READY`
- `DISARMED`

## 6. 错误码

| 错误码 | 含义 |
| --- | --- |
| `CRC` | CRC 校验失败 |
| `FORMAT` | 帧格式或字段无效 |
| `BUSY` | 正在执行其他任务或机构状态不允许新任务 |
| `NOT_ARMED` | 尚未发送 `ARM` |
| `CALIBRATION_REQUIRED` | 关节零位或 A4 纸标定缺失 |
| `CALIBRATION_STALE` | 关节零位或连杆配置改变，纸面标定已失效 |
| `LIFT_REFERENCE_REQUIRED` | 升降未确认最高点参考，或当前不在顶部 |
| `OUT_OF_PAPER` | 源点或目标点超出 `0～297 mm × 0～210 mm` |
| `UNREACHABLE_SOURCE` | 源点映射后无合法关节逆解 |
| `UNREACHABLE_TARGET` | 目标点映射后无合法关节逆解 |
| `WRIST_RANGE` | 所有合法肩肘组合都会使腕部超出 `0°～270°` |
| `FEEDBACK_TIMEOUT` | 关节反馈超时 |
| `MOTION_TIMEOUT` | 关节运动超时 |
| `MOTOR_IO` | 电机、升降或控制链路失败 |

解析失败且无法可信取得任务序号时，STM32 使用 `SEQ=0` 回复错误。

## 7. 幂等与重发

MaixCAM2 可在未收到回复时重发相同 `SEQ`：

- 相同任务仍在执行：STM32 回复当前 `STATE`；
- 相同任务已经完成：STM32重新回复 `DONE`；
- 相同任务已经失败：STM32重新回复原错误；
- 不同任务在旧任务执行期间到达：STM32回复 `BUSY`。

MaixCAM2 在收到 `ACK` 后不得用新的 `SEQ` 重复发送同一物理任务。

## 8. 自动抓取流程

STM32 自主执行：

1. 腕部回到 `135°`；
2. 移动到源点；
3. 下降到安全最低点；
4. 电磁铁吸附并等待 `300 ms`；
5. 上升到顶部；
6. 移动到目标点；
7. 根据源点、目标点前臂方向和 `ROT` 执行腕部补偿；
8. 等待 `500 ms`；
9. 下降到安全最低点；
10. 电磁铁释放并等待 `300 ms`；
11. 上升到顶部；
12. 腕部回到 `135°`；
13. 回复 `DONE`。

腕部补偿公式：

```text
source_forearm = J1_source + J2_source
target_forearm = J1_target + J2_target
wrist_target = 135° + wrist_direction × (ROT - (target_forearm - source_forearm))
```

STM32 枚举源点和目标点的合法肘型组合，选择腕部不越界、关节运动距离较短且尽量不切换肘型的组合。

## 9. 联调顺序

1. 仅连接 UART，发送带正确 CRC 的 `STATUS`，确认 STM32 回复；
2. 验证错误 CRC 返回 `CRC`；
3. 完成关节零位、升降顶部参考和 A4 四点标定；
4. 空载发送 `ARM`，等待 `READY`；
5. 电磁铁断电或移除负载，发送小范围 `TASK`；
6. 验证重复 `SEQ` 不会执行第二次抓取；
7. 最后接入真实碎片并连续测试。
