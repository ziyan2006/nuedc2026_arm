# STM32F103 二自由度机械臂实现计划

> **面向 AI 代理的工作者：** 必需子技能：使用 superpowers:subagent-driven-development（推荐）或 superpowers:executing-plans 逐任务实现此计划。步骤使用复选框（`- [ ]`）语法来跟踪进度。

**目标：** 基于 STM32F103C8T6 和两台独立串口连接的 F32C 电机，实现电脑发送 `GOTO X Y` 后由 MCU 完成逆运动学、安全检查和空载关节空间点到点控制。

**架构：** 从厂商 STM32F103 位置闭环例程提取 CMSIS、标准外设库和 F32C 协议事实，但将协议、运动学、命令解析和控制状态机重写为可在主机测试的纯 C 模块。USART1 连接电脑，USART2 和 USART3 分别连接肩、肘电机；硬件层只负责字节收发、DMA 空闲帧接收和毫秒时钟。

**技术栈：** C11、STM32F10x Standard Peripheral Library、Keil MDK 工程、MSVC 主机单元测试、ARM GNU Toolchain 交叉编译语法检查、PowerShell 验证脚本。

**提交策略：** 未获得用户明确提交授权前，不执行 `git commit`。每个任务结束时运行测试并用 `git status --short`、`git diff --check` 保留可审查工作树。

---

## 文件结构

计划创建以下结构：

```text
firmware/
  App/Inc/arm_config.h
  App/Inc/arm_controller.h
  App/Inc/arm_kinematics.h
  App/Inc/command_parser.h
  App/Inc/f32c_protocol.h
  App/Src/arm_controller.c
  App/Src/arm_kinematics.c
  App/Src/command_parser.c
  App/Src/f32c_protocol.c
  BSP/Inc/bsp_serial.h
  BSP/Inc/bsp_time.h
  BSP/Src/bsp_serial.c
  BSP/Src/bsp_time.c
  CMSIS/core_cm3.c
  CMSIS/core_cm3.h
  CMSIS/startup_stm32f10x_md.s
  Core/Inc/stm32f10x_conf.h
  Core/Inc/stm32f10x_it.h
  Core/Src/main.c
  Core/Src/stm32f10x_it.c
  Core/Src/system_stm32f10x.c
  Drivers/STM32F10x_StdPeriph_Driver/inc/*.h
  Drivers/STM32F10x_StdPeriph_Driver/src/*.c
  MDK-ARM/ArmController.uvprojx
  MDK-ARM/ArmController.uvoptx
tests/host/test_common.h
tests/host/test_f32c_protocol.c
tests/host/test_arm_kinematics.c
tests/host/test_command_parser.c
tests/host/test_arm_controller.c
tools/import_vendor_base.ps1
tools/run_host_tests.ps1
tools/check_firmware_compile.ps1
```

职责约束：

- `App` 不包含 `stm32f10x.h`，确保业务逻辑可由主机编译器运行。
- `BSP` 是唯一直接访问 USART、DMA、GPIO、NVIC 和 SysTick 的目录。
- `Core/Src/main.c` 只做初始化、事件转发和周期调用，不组装协议帧、不计算逆运动学。
- F32C 目标角度统一使用 `0.1°` 的有符号 `int32_t`，业务层关节角使用 `float` 度数。

---

### 任务 1：导入最小厂商底座并建立测试入口

**文件：**
- 创建：`tools/import_vendor_base.ps1`
- 创建：`tests/host/test_common.h`
- 创建：`tools/run_host_tests.ps1`
- 导入：`firmware/CMSIS/*`
- 导入：`firmware/Core/Inc/stm32f10x_conf.h`
- 导入：`firmware/Core/Src/system_stm32f10x.c`
- 导入：`firmware/Drivers/STM32F10x_StdPeriph_Driver/inc/*`
- 导入：`firmware/Drivers/STM32F10x_StdPeriph_Driver/src/*`

- [ ] **步骤 1：编写厂商底座导入脚本**

`tools/import_vendor_base.ps1` 必须从固定资料包解压，按文件名定位厂商工程根目录，并只复制 CMSIS、系统时钟、配置头和标准外设库：

```powershell
$ErrorActionPreference = 'Stop'
$repo = Split-Path -Parent $PSScriptRoot
$archive = 'E:\无刷电机\5.控制例程\F32C电机TTL-F1控制例程（位置闭环）.zip'
$temp = Join-Path $env:TEMP ("f32c-import-" + [guid]::NewGuid().ToString('N'))

New-Item -ItemType Directory -Path $temp | Out-Null
Expand-Archive -LiteralPath $archive -DestinationPath $temp
$project = Get-ChildItem -LiteralPath $temp -Recurse -File -Filter 'MiniBalance.uvprojx' | Select-Object -First 1
if (-not $project) { throw 'MiniBalance.uvprojx not found in vendor archive.' }
$vendorRoot = Split-Path -Parent (Split-Path -Parent $project.FullName)

$copies = @(
  @{ Source = Join-Path $vendorRoot 'MiniBalance_COER\core_cm3.c'; Destination = 'firmware\CMSIS\core_cm3.c' },
  @{ Source = Join-Path $vendorRoot 'MiniBalance_COER\core_cm3.h'; Destination = 'firmware\CMSIS\core_cm3.h' },
  @{ Source = Join-Path $vendorRoot 'MiniBalance_COER\startup_stm32f10x_md.s'; Destination = 'firmware\CMSIS\startup_stm32f10x_md.s' },
  @{ Source = Join-Path $vendorRoot 'USER\system_stm32f10x.c'; Destination = 'firmware\Core\Src\system_stm32f10x.c' },
  @{ Source = Join-Path $vendorRoot 'USER\system_stm32f10x.h'; Destination = 'firmware\Core\Inc\system_stm32f10x.h' },
  @{ Source = Join-Path $vendorRoot 'USER\stm32f10x.h'; Destination = 'firmware\Core\Inc\stm32f10x.h' },
  @{ Source = Join-Path $vendorRoot 'USER\stm32f10x_conf.h'; Destination = 'firmware\Core\Inc\stm32f10x_conf.h' }
)

foreach ($copy in $copies) {
  $destination = Join-Path $repo $copy.Destination
  New-Item -ItemType Directory -Force -Path (Split-Path -Parent $destination) | Out-Null
  Copy-Item -LiteralPath $copy.Source -Destination $destination -Force
}

$driverRoot = Join-Path $repo 'firmware\Drivers\STM32F10x_StdPeriph_Driver'
New-Item -ItemType Directory -Force -Path (Join-Path $driverRoot 'inc') | Out-Null
New-Item -ItemType Directory -Force -Path (Join-Path $driverRoot 'src') | Out-Null
Copy-Item -Path (Join-Path $vendorRoot 'STM32F10x_FWLib\inc\*') `
  -Destination (Join-Path $driverRoot 'inc') -Force
Copy-Item -Path (Join-Path $vendorRoot 'STM32F10x_FWLib\src\*') `
  -Destination (Join-Path $driverRoot 'src') -Force
```

- [ ] **步骤 2：运行导入脚本并检查文件**

运行：

```powershell
pwsh -File tools/import_vendor_base.ps1
Test-Path firmware/CMSIS/core_cm3.c
Test-Path firmware/Drivers/STM32F10x_StdPeriph_Driver/src/stm32f10x_usart.c
```

预期：两个 `Test-Path` 均输出 `True`，且仓库中不出现厂商 `OBJ`、OLED、按键、ADC 或用户 GUI 文件。

- [ ] **步骤 3：创建主机测试公共断言**

`tests/host/test_common.h`：

```c
#ifndef TEST_COMMON_H
#define TEST_COMMON_H

#include <math.h>
#include <stdio.h>

#define ASSERT_TRUE(condition) do { \
    if (!(condition)) { \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition); \
        return 1; \
    } \
} while (0)

#define ASSERT_EQ_INT(expected, actual) do { \
    long expected_value = (long)(expected); \
    long actual_value = (long)(actual); \
    if (expected_value != actual_value) { \
        printf("FAIL %s:%d: expected %ld, actual %ld\n", \
               __FILE__, __LINE__, expected_value, actual_value); \
        return 1; \
    } \
} while (0)

#define ASSERT_NEAR(expected, actual, tolerance) do { \
    double difference = fabs((double)(expected) - (double)(actual)); \
    if (difference > (double)(tolerance)) { \
        printf("FAIL %s:%d: expected %.6f, actual %.6f\n", \
               __FILE__, __LINE__, (double)(expected), (double)(actual)); \
        return 1; \
    } \
} while (0)

#endif
```

- [ ] **步骤 4：创建测试运行脚本并验证空测试集失败**

`tools/run_host_tests.ps1` 使用 Visual Studio 18 的开发环境，逐个编译并执行测试：

```powershell
$ErrorActionPreference = 'Stop'
$repo = Split-Path -Parent $PSScriptRoot
$vsDevCmd = 'C:\Program Files\Microsoft Visual Studio\18\Community\Common7\Tools\VsDevCmd.bat'
$build = Join-Path $repo 'build\host'
New-Item -ItemType Directory -Force -Path $build | Out-Null

$tests = @(
  @{ Name = 'f32c_protocol'; Sources = @('tests\host\test_f32c_protocol.c', 'firmware\App\Src\f32c_protocol.c') },
  @{ Name = 'arm_kinematics'; Sources = @('tests\host\test_arm_kinematics.c', 'firmware\App\Src\arm_kinematics.c') },
  @{ Name = 'command_parser'; Sources = @('tests\host\test_command_parser.c', 'firmware\App\Src\command_parser.c') },
  @{ Name = 'arm_controller'; Sources = @('tests\host\test_arm_controller.c', 'firmware\App\Src\arm_controller.c', 'firmware\App\Src\arm_kinematics.c') }
)

foreach ($test in $tests) {
  $sourceArgs = ($test.Sources | ForEach-Object { '"' + (Join-Path $repo $_) + '"' }) -join ' '
  $exe = Join-Path $build ("test_" + $test.Name + '.exe')
  $command = '"' + $vsDevCmd + '" -arch=x64 -host_arch=x64 >nul && cl /nologo /W4 /WX /std:c11 ' +
             '/I"' + (Join-Path $repo 'firmware\App\Inc') + '" ' +
             '/I"' + (Join-Path $repo 'tests\host') + '" ' +
             $sourceArgs + ' /Fe:"' + $exe + '" && "' + $exe + '"'
  cmd /d /s /c $command
  if ($LASTEXITCODE -ne 0) { throw "Host test failed: $($test.Name)" }
}
```

运行：`pwsh -File tools/run_host_tests.ps1`

预期：FAIL，首个测试源文件尚不存在。此失败证明脚本确实尝试构建测试，而不是静默跳过。

- [ ] **步骤 5：检查工作树**

运行：

```powershell
git diff --check
git status --short
```

预期：无空白错误；显示新建的底座、测试基础文件和工具脚本。

---

### 任务 2：实现并测试 F32C 协议模块

**文件：**
- 创建：`firmware/App/Inc/f32c_protocol.h`
- 创建：`firmware/App/Src/f32c_protocol.c`
- 创建：`tests/host/test_f32c_protocol.c`

- [ ] **步骤 1：编写协议失败测试**

`tests/host/test_f32c_protocol.c`：

```c
#include <stdint.h>
#include <string.h>
#include "f32c_protocol.h"
#include "test_common.h"

static int assert_bytes(const uint8_t *expected, const uint8_t *actual, size_t length)
{
    ASSERT_TRUE(memcmp(expected, actual, length) == 0);
    return 0;
}

int main(void)
{
    uint8_t frame[16] = {0};
    const uint8_t enable_expected[] = {0x7A, 0x01, 0x06, 0x7D, 0x7B};
    const uint8_t feedback_expected[] = {0x7A, 0x01, 0x0E, 0x01, 0x74, 0x7B};
    const uint8_t position_expected[] = {0x7A, 0x02, 0x02, 0xFF, 0xFF, 0xFC, 0x18, 0x9E, 0x7B};
    f32c_feedback_t feedback;
    uint8_t response[] = {0x7A, 0x02, 0x01, 0x00, 0x00, 0x04, 0xD2, 0xAF, 0x7B};

    ASSERT_EQ_INT(5, f32c_build_enable(1, frame, sizeof(frame)));
    ASSERT_EQ_INT(0, assert_bytes(enable_expected, frame, sizeof(enable_expected)));
    ASSERT_EQ_INT(6, f32c_build_feedback_request(1, F32C_FEEDBACK_TOTAL_ANGLE, frame, sizeof(frame)));
    ASSERT_EQ_INT(0, assert_bytes(feedback_expected, frame, sizeof(feedback_expected)));
    ASSERT_EQ_INT(9, f32c_build_position(2, -1000, frame, sizeof(frame)));
    ASSERT_EQ_INT(0, assert_bytes(position_expected, frame, sizeof(position_expected)));
    ASSERT_TRUE(f32c_parse_feedback(response, sizeof(response), &feedback));
    ASSERT_EQ_INT(2, feedback.motor_id);
    ASSERT_EQ_INT(F32C_FEEDBACK_TOTAL_ANGLE, feedback.type);
    ASSERT_EQ_INT(1234, feedback.value);

    response[7] ^= 0x01;
    ASSERT_TRUE(!f32c_parse_feedback(response, sizeof(response), &feedback));
    return 0;
}
```

- [ ] **步骤 2：运行测试验证失败**

运行：

```powershell
pwsh -File tools/run_host_tests.ps1
```

预期：FAIL，提示缺少 `f32c_protocol.h` 或未定义协议函数。

- [ ] **步骤 3：定义协议接口**

`firmware/App/Inc/f32c_protocol.h`：

```c
#ifndef F32C_PROTOCOL_H
#define F32C_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
    F32C_FEEDBACK_SPEED = 0,
    F32C_FEEDBACK_TOTAL_ANGLE = 1,
    F32C_FEEDBACK_MECHANICAL_ANGLE = 2,
    F32C_FEEDBACK_ACCELERATION = 3,
    F32C_FEEDBACK_BUS_VOLTAGE = 4
} f32c_feedback_type_t;

typedef struct {
    uint8_t motor_id;
    f32c_feedback_type_t type;
    int32_t value;
} f32c_feedback_t;

uint8_t f32c_bcc(const uint8_t *data, size_t length);
size_t f32c_build_enable(uint8_t motor_id, uint8_t *frame, size_t capacity);
size_t f32c_build_disable(uint8_t motor_id, uint8_t *frame, size_t capacity);
size_t f32c_build_mode(uint8_t motor_id, uint16_t mode, uint8_t *frame, size_t capacity);
size_t f32c_build_speed(uint8_t motor_id, int16_t rpm, uint8_t *frame, size_t capacity);
size_t f32c_build_position(uint8_t motor_id, int32_t angle_tenths, uint8_t *frame, size_t capacity);
size_t f32c_build_feedback_request(uint8_t motor_id, f32c_feedback_type_t type,
                                   uint8_t *frame, size_t capacity);
size_t f32c_build_clear_turns(uint8_t motor_id, uint8_t *frame, size_t capacity);
size_t f32c_build_set_zero(uint8_t motor_id, uint8_t *frame, size_t capacity);
bool f32c_parse_feedback(const uint8_t *frame, size_t length, f32c_feedback_t *feedback);

#endif
```

- [ ] **步骤 4：实现最小协议代码**

`firmware/App/Src/f32c_protocol.c` 使用一个内部 `build_frame()` 统一写入 `0x7A`、ID、功能码、数据、BCC、`0x7B`；多字节整数必须按大端写入。`f32c_parse_feedback()` 必须验证长度为 9、帧头、帧尾、BCC 和反馈类型范围，再将 4 字节值解析为有符号 `int32_t`。

位置 `-1000` 的数据字节必须为 `FF FF FC 18`。清零累计转角使用功能码 `0x09`，设置单圈零点使用功能码 `0x0A`。

- [ ] **步骤 5：运行协议测试验证通过**

运行：`pwsh -File tools/run_host_tests.ps1`

预期：`test_f32c_protocol.exe` 退出码为 0；后续尚未创建的测试仍按顺序失败。

---

### 任务 3：实现并测试二维机械臂运动学

**文件：**
- 创建：`firmware/App/Inc/arm_config.h`
- 创建：`firmware/App/Inc/arm_kinematics.h`
- 创建：`firmware/App/Src/arm_kinematics.c`
- 创建：`tests/host/test_arm_kinematics.c`

- [ ] **步骤 1：编写运动学失败测试**

`tests/host/test_arm_kinematics.c`：

```c
#include "arm_config.h"
#include "arm_kinematics.h"
#include "test_common.h"

int main(void)
{
    arm_point_t point;
    arm_ik_solution_t solution;

    arm_forward(0.0f, 0.0f, &point);
    ASSERT_NEAR(303.88f, point.x_mm, 0.02f);
    ASSERT_NEAR(0.0f, point.y_mm, 0.02f);

    ASSERT_EQ_INT(ARM_IK_OK, arm_inverse(151.94f, 151.94f, 0.0f, 0.0f, &solution));
    ASSERT_TRUE(solution.shoulder_deg >= ARM_SHOULDER_MIN_DEG);
    ASSERT_TRUE(solution.shoulder_deg <= ARM_SHOULDER_MAX_DEG);
    ASSERT_TRUE(solution.elbow_deg >= ARM_ELBOW_MIN_DEG);
    ASSERT_TRUE(solution.elbow_deg <= ARM_ELBOW_MAX_DEG);

    arm_forward(solution.shoulder_deg, solution.elbow_deg, &point);
    ASSERT_NEAR(151.94f, point.x_mm, 0.05f);
    ASSERT_NEAR(151.94f, point.y_mm, 0.05f);

    ASSERT_EQ_INT(ARM_IK_UNREACHABLE, arm_inverse(304.0f, 0.0f, 0.0f, 0.0f, &solution));
    ASSERT_EQ_INT(ARM_IK_JOINT_LIMIT, arm_inverse(-303.0f, 0.0f, 0.0f, 0.0f, &solution));
    ASSERT_EQ_INT(ARM_IK_OK, arm_inverse(303.88f, 0.0f, 0.0f, 0.0f, &solution));
    ASSERT_NEAR(0.0f, solution.shoulder_deg, 0.05f);
    ASSERT_NEAR(0.0f, solution.elbow_deg, 0.05f);
    return 0;
}
```

- [ ] **步骤 2：运行测试验证失败**

运行：`pwsh -File tools/run_host_tests.ps1`

预期：FAIL，提示缺少 `arm_config.h` 或运动学函数。

- [ ] **步骤 3：定义固定机械参数和运动学类型**

`firmware/App/Inc/arm_config.h`：

```c
#ifndef ARM_CONFIG_H
#define ARM_CONFIG_H

#define ARM_LINK_1_MM 151.94f
#define ARM_LINK_2_MM 151.94f
#define ARM_SHOULDER_MIN_DEG (-90.0f)
#define ARM_SHOULDER_MAX_DEG 90.0f
#define ARM_ELBOW_MIN_DEG (-150.0f)
#define ARM_ELBOW_MAX_DEG 150.0f
#define ARM_DEFAULT_SPEED_RPM 5
#define ARM_POSITION_TOLERANCE_DEG 1.0f
#define ARM_FEEDBACK_TIMEOUT_MS 200u
#define ARM_MOTION_TIMEOUT_MS 10000u
#define ARM_ZERO_CONFIRM_TIMEOUT_MS 10000u

#endif
```

`firmware/App/Inc/arm_kinematics.h`：

```c
#ifndef ARM_KINEMATICS_H
#define ARM_KINEMATICS_H

typedef struct {
    float x_mm;
    float y_mm;
} arm_point_t;

typedef struct {
    float shoulder_deg;
    float elbow_deg;
} arm_ik_solution_t;

typedef enum {
    ARM_IK_OK = 0,
    ARM_IK_UNREACHABLE,
    ARM_IK_JOINT_LIMIT,
    ARM_IK_INVALID_ARGUMENT
} arm_ik_status_t;

void arm_forward(float shoulder_deg, float elbow_deg, arm_point_t *point);
arm_ik_status_t arm_inverse(float x_mm, float y_mm,
                            float current_shoulder_deg, float current_elbow_deg,
                            arm_ik_solution_t *solution);

#endif
```

- [ ] **步骤 4：实现正逆运动学与最近解选择**

实现要求：

- 使用 `atan2f`、`acosf`、`sinf`、`cosf`；
- `c2` 仅在距离边界小于 `1e-5f` 时夹紧到 `[-1, 1]`，更大越界返回 `ARM_IK_UNREACHABLE`；
- 分别计算 `+acosf(c2)` 和 `-acosf(c2)` 两组解；
- 删除超过关节范围的解；
- 两组都有效时，选择 `abs(θ1-current1)+abs(θ2-current2)` 最小者；
- 所有公开角度使用度数，内部三角函数使用弧度。

- [ ] **步骤 5：运行运动学测试验证通过**

运行：`pwsh -File tools/run_host_tests.ps1`

预期：协议和运动学测试通过；下一个未创建测试失败。

---

### 任务 4：实现电脑串口命令解析

**文件：**
- 创建：`firmware/App/Inc/command_parser.h`
- 创建：`firmware/App/Src/command_parser.c`
- 创建：`tests/host/test_command_parser.c`

- [ ] **步骤 1：编写命令解析失败测试**

`tests/host/test_command_parser.c`：

```c
#include "command_parser.h"
#include "test_common.h"

int main(void)
{
    arm_command_t command;

    ASSERT_TRUE(command_parse("GOTO 200 80", &command));
    ASSERT_EQ_INT(ARM_COMMAND_GOTO, command.type);
    ASSERT_NEAR(200.0f, command.x_mm, 0.001f);
    ASSERT_NEAR(80.0f, command.y_mm, 0.001f);

    ASSERT_TRUE(command_parse("  status  ", &command));
    ASSERT_EQ_INT(ARM_COMMAND_STATUS, command.type);
    ASSERT_TRUE(command_parse("ZERO PREPARE", &command));
    ASSERT_EQ_INT(ARM_COMMAND_ZERO_PREPARE, command.type);
    ASSERT_TRUE(command_parse("zero confirm", &command));
    ASSERT_EQ_INT(ARM_COMMAND_ZERO_CONFIRM, command.type);
    ASSERT_TRUE(!command_parse("GOTO 10", &command));
    ASSERT_TRUE(!command_parse("GOTO nan 20", &command));
    ASSERT_TRUE(!command_parse("GOTO 10 20 EXTRA", &command));
    ASSERT_TRUE(!command_parse("UNKNOWN", &command));
    return 0;
}
```

- [ ] **步骤 2：运行测试验证失败**

运行：`pwsh -File tools/run_host_tests.ps1`

预期：FAIL，提示缺少命令解析接口。

- [ ] **步骤 3：定义命令类型**

`firmware/App/Inc/command_parser.h`：

```c
#ifndef COMMAND_PARSER_H
#define COMMAND_PARSER_H

#include <stdbool.h>

typedef enum {
    ARM_COMMAND_INVALID = 0,
    ARM_COMMAND_ENABLE,
    ARM_COMMAND_DISABLE,
    ARM_COMMAND_GOTO,
    ARM_COMMAND_STATUS,
    ARM_COMMAND_STOP,
    ARM_COMMAND_ZERO_PREPARE,
    ARM_COMMAND_ZERO_CONFIRM,
    ARM_COMMAND_HELP
} arm_command_type_t;

typedef struct {
    arm_command_type_t type;
    float x_mm;
    float y_mm;
} arm_command_t;

bool command_parse(const char *line, arm_command_t *command);

#endif
```

- [ ] **步骤 4：实现严格、无动态分配的解析器**

实现要求：

- 拷贝到固定 `96` 字节局部缓冲区，超长输入返回 `false`；
- 去除首尾空白并将命令关键字转成大写；
- 使用 `strtof` 解析 `GOTO` 两个参数，同时检查 `isfinite()`；
- 参数后除空白外不能有额外字符；
- 不修改调用者原始字符串；
- 空行和未知命令返回 `false`。

- [ ] **步骤 5：运行解析测试验证通过**

运行：`pwsh -File tools/run_host_tests.ps1`

预期：前三组测试通过；控制器测试尚未创建时失败。

---

### 任务 5：实现可测试的机械臂状态机

**文件：**
- 创建：`firmware/App/Inc/arm_controller.h`
- 创建：`firmware/App/Src/arm_controller.c`
- 创建：`tests/host/test_arm_controller.c`

- [ ] **步骤 1：编写状态机失败测试**

`tests/host/test_arm_controller.c` 使用伪电机端口记录调用：

```c
#include <string.h>
#include "arm_controller.h"
#include "test_common.h"

typedef struct {
    int enable_count;
    int disable_count;
    int position_count;
    int zero_count;
    int clear_turns_count;
    int32_t last_position_tenths;
} fake_motor_t;

static bool fake_enable(void *context) { ((fake_motor_t *)context)->enable_count++; return true; }
static bool fake_disable(void *context) { ((fake_motor_t *)context)->disable_count++; return true; }
static bool fake_mode(void *context) { (void)context; return true; }
static bool fake_speed(void *context, int16_t rpm) { (void)context; return rpm == 5; }
static bool fake_position(void *context, int32_t value) {
    fake_motor_t *motor = context;
    motor->position_count++;
    motor->last_position_tenths = value;
    return true;
}
static bool fake_request(void *context) { (void)context; return true; }
static bool fake_zero(void *context) { ((fake_motor_t *)context)->zero_count++; return true; }
static bool fake_clear(void *context) { ((fake_motor_t *)context)->clear_turns_count++; return true; }

int main(void)
{
    arm_controller_t controller;
    fake_motor_t shoulder = {0};
    fake_motor_t elbow = {0};
    arm_motor_port_t shoulder_port = {
        &shoulder, fake_enable, fake_disable, fake_mode, fake_speed,
        fake_position, fake_request, fake_zero, fake_clear
    };
    arm_motor_port_t elbow_port = {
        &elbow, fake_enable, fake_disable, fake_mode, fake_speed,
        fake_position, fake_request, fake_zero, fake_clear
    };

    arm_controller_init(&controller, shoulder_port, elbow_port, 0u);
    ASSERT_EQ_INT(ARM_STATE_DISABLED, arm_controller_state(&controller));
    ASSERT_EQ_INT(ARM_RESULT_OK, arm_controller_enable(&controller, 0u));
    arm_controller_on_angle(&controller, ARM_JOINT_SHOULDER, 0.0f, 10u);
    arm_controller_on_angle(&controller, ARM_JOINT_ELBOW, 0.0f, 10u);
    arm_controller_tick(&controller, 10u);
    ASSERT_EQ_INT(ARM_STATE_READY, arm_controller_state(&controller));

    ASSERT_EQ_INT(ARM_RESULT_OK, arm_controller_goto(&controller, 151.94f, 151.94f, 20u));
    ASSERT_EQ_INT(ARM_STATE_MOVING, arm_controller_state(&controller));
    ASSERT_EQ_INT(1, shoulder.position_count);
    ASSERT_EQ_INT(1, elbow.position_count);
    ASSERT_EQ_INT(ARM_RESULT_BUSY, arm_controller_goto(&controller, 200.0f, 0.0f, 30u));

    arm_controller_on_angle(&controller, ARM_JOINT_SHOULDER, 0.0f, 40u);
    arm_controller_on_angle(&controller, ARM_JOINT_ELBOW, 90.0f, 40u);
    arm_controller_tick(&controller, 40u);
    ASSERT_EQ_INT(ARM_STATE_READY, arm_controller_state(&controller));

    ASSERT_EQ_INT(ARM_RESULT_OK, arm_controller_zero_prepare(&controller, 50u));
    ASSERT_EQ_INT(ARM_RESULT_OK, arm_controller_zero_confirm(&controller, 60u));
    ASSERT_EQ_INT(1, shoulder.zero_count);
    ASSERT_EQ_INT(1, shoulder.clear_turns_count);

    arm_controller_tick(&controller, 300u);
    ASSERT_EQ_INT(ARM_STATE_FAULT, arm_controller_state(&controller));
    ASSERT_TRUE(shoulder.disable_count > 0);
    ASSERT_TRUE(elbow.disable_count > 0);
    return 0;
}
```

- [ ] **步骤 2：运行测试验证失败**

运行：`pwsh -File tools/run_host_tests.ps1`

预期：FAIL，提示缺少 `arm_controller.h` 或控制器函数。

- [ ] **步骤 3：定义控制器接口和电机端口**

`firmware/App/Inc/arm_controller.h` 必须定义：

```c
typedef enum { ARM_JOINT_SHOULDER = 0, ARM_JOINT_ELBOW = 1 } arm_joint_t;
typedef enum { ARM_STATE_DISABLED, ARM_STATE_ENABLING, ARM_STATE_READY,
               ARM_STATE_MOVING, ARM_STATE_ZERO_PENDING, ARM_STATE_FAULT } arm_state_t;
typedef enum { ARM_RESULT_OK, ARM_RESULT_NOT_ENABLED, ARM_RESULT_BUSY,
               ARM_RESULT_UNREACHABLE, ARM_RESULT_JOINT_LIMIT,
               ARM_RESULT_FEEDBACK_TIMEOUT, ARM_RESULT_MOTION_TIMEOUT,
               ARM_RESULT_MOTOR_IO, ARM_RESULT_INVALID_STATE } arm_result_t;

typedef struct {
    void *context;
    bool (*enable)(void *context);
    bool (*disable)(void *context);
    bool (*set_position_mode)(void *context);
    bool (*set_speed)(void *context, int16_t rpm);
    bool (*set_position)(void *context, int32_t angle_tenths);
    bool (*request_angle)(void *context);
    bool (*set_zero)(void *context);
    bool (*clear_turns)(void *context);
} arm_motor_port_t;

typedef struct {
    arm_state_t state;
    arm_result_t fault;
    arm_motor_port_t motors[2];
    float current_deg[2];
    float target_deg[2];
    bool feedback_valid[2];
    uint32_t feedback_ms[2];
    uint32_t motion_start_ms;
    uint32_t zero_deadline_ms;
    uint32_t next_feedback_request_ms;
} arm_controller_t;

void arm_controller_init(arm_controller_t *controller,
                         arm_motor_port_t shoulder, arm_motor_port_t elbow,
                         uint32_t now_ms);
arm_result_t arm_controller_enable(arm_controller_t *controller, uint32_t now_ms);
arm_result_t arm_controller_disable(arm_controller_t *controller);
arm_result_t arm_controller_stop(arm_controller_t *controller);
arm_result_t arm_controller_goto(arm_controller_t *controller,
                                 float x_mm, float y_mm, uint32_t now_ms);
arm_result_t arm_controller_zero_prepare(arm_controller_t *controller, uint32_t now_ms);
arm_result_t arm_controller_zero_confirm(arm_controller_t *controller, uint32_t now_ms);
void arm_controller_on_angle(arm_controller_t *controller, arm_joint_t joint,
                             float angle_deg, uint32_t now_ms);
void arm_controller_tick(arm_controller_t *controller, uint32_t now_ms);
arm_state_t arm_controller_state(const arm_controller_t *controller);
arm_result_t arm_controller_fault(const arm_controller_t *controller);
void arm_controller_current_point(const arm_controller_t *controller, arm_point_t *point);
```

头文件同时包含 `<stdbool.h>`、`<stdint.h>` 和 `arm_kinematics.h`，确保上述类型可独立编译。

- [ ] **步骤 4：实现最小状态机**

行为必须与规格一致：

- 初始化状态为 `DISABLED`；
- `enable` 依次调用两电机使能、位置模式、速度设置和角度请求，进入 `ENABLING`；
- 两路角度均收到后，`tick` 将状态切换到 `READY`；
- `goto` 只允许在 `READY`，调用逆运动学并下发两个目标；
- 到位条件为两个关节误差均 `≤1°`；
- `MOVING` 中新目标返回 `ARM_RESULT_BUSY`；
- 任一反馈超过 `200 ms` 未更新或运动超过 `10 s`，失能两个电机并进入 `FAULT`；
- 零位确认必须在 10 秒窗口内，依次设置单圈零点、清零累计转角并请求新反馈；
- `stop`、`disable` 和故障路径必须同时失能两台电机。

- [ ] **步骤 5：运行全部主机测试**

运行：`pwsh -File tools/run_host_tests.ps1`

预期：四个测试可执行文件全部退出码为 0。

---

### 任务 6：实现 USART1/2/3、DMA 和毫秒时钟 BSP

**文件：**
- 创建：`firmware/BSP/Inc/bsp_serial.h`
- 创建：`firmware/BSP/Src/bsp_serial.c`
- 创建：`firmware/BSP/Inc/bsp_time.h`
- 创建：`firmware/BSP/Src/bsp_time.c`
- 创建：`firmware/Core/Inc/stm32f10x_it.h`
- 创建：`firmware/Core/Src/stm32f10x_it.c`
- 创建：`tools/check_firmware_compile.ps1`

- [ ] **步骤 1：定义 BSP 接口**

`bsp_serial.h` 公开：

```c
typedef enum { BSP_MOTOR_SHOULDER = 0, BSP_MOTOR_ELBOW = 1 } bsp_motor_t;

void bsp_serial_init(void);
bool bsp_pc_take_line(char *line, size_t capacity);
void bsp_pc_write(const char *text);
bool bsp_motor_send(bsp_motor_t motor, const uint8_t *data, size_t length);
bool bsp_motor_take_frame(bsp_motor_t motor, uint8_t *frame, size_t capacity, size_t *length);
void bsp_serial_usart1_irq(void);
void bsp_serial_usart2_irq(void);
void bsp_serial_usart3_irq(void);
```

`bsp_time.h` 公开：

```c
void bsp_time_init(void);
uint32_t bsp_time_now_ms(void);
void bsp_time_systick_irq(void);
```

- [ ] **步骤 2：实现三路串口初始化**

固定映射：

- USART1：PA9 TX、PA10 RX、RXNE 中断、电脑行缓冲；
- USART2：PA2 TX、PA3 RX、DMA1 Channel6、IDLE 中断、肩关节；
- USART3：PB10 TX、PB11 RX、DMA1 Channel3、IDLE 中断、肘关节；
- 三路均为 `115200 8N1`；
- 电机 TX 先使用阻塞发送，避免首版引入 TX DMA 状态复杂度；
- 两路电机 RX 缓冲区均为 16 字节，IDLE 中断记录实际接收长度后立即重装 DMA。

电脑命令行缓冲区固定为 96 字节。发生溢出后丢弃整行，直到收到下一个换行符才恢复接收。

- [ ] **步骤 3：实现中断薄转发**

`stm32f10x_it.c` 中断函数只调用 BSP：

```c
void SysTick_Handler(void) { bsp_time_systick_irq(); }
void USART1_IRQHandler(void) { bsp_serial_usart1_irq(); }
void USART2_IRQHandler(void) { bsp_serial_usart2_irq(); }
void USART3_IRQHandler(void) { bsp_serial_usart3_irq(); }
```

- [ ] **步骤 4：创建 ARM 编译检查脚本**

`tools/check_firmware_compile.ps1` 定位 `arm-none-eabi-gcc`，以 Cortex-M3、Thumb、C11 和完整警告编译当前已经存在的项目 C 文件到 `build/arm-check`：

```powershell
$ErrorActionPreference = 'Stop'
$repo = Split-Path -Parent $PSScriptRoot
$compiler = 'E:\arm-gnu-toolchain-15.2.rel1-mingw-w64-i686-arm-none-eabi\bin\arm-none-eabi-gcc.exe'
$build = Join-Path $repo 'build\arm-check'
New-Item -ItemType Directory -Force -Path $build | Out-Null

$includes = @(
  'firmware\App\Inc', 'firmware\BSP\Inc', 'firmware\Core\Inc', 'firmware\CMSIS',
  'firmware\Drivers\STM32F10x_StdPeriph_Driver\inc'
) | ForEach-Object { '-I' + (Join-Path $repo $_) }

$projectSources = @(
  Get-ChildItem -LiteralPath (Join-Path $repo 'firmware\App\Src') -File -Filter '*.c'
  Get-ChildItem -LiteralPath (Join-Path $repo 'firmware\BSP\Src') -File -Filter '*.c'
  Get-ChildItem -LiteralPath (Join-Path $repo 'firmware\Core\Src') -File -Filter '*.c'
)
$supportSources = @(
  'firmware\CMSIS\core_cm3.c',
  'firmware\Drivers\STM32F10x_StdPeriph_Driver\src\misc.c',
  'firmware\Drivers\STM32F10x_StdPeriph_Driver\src\stm32f10x_dma.c',
  'firmware\Drivers\STM32F10x_StdPeriph_Driver\src\stm32f10x_gpio.c',
  'firmware\Drivers\STM32F10x_StdPeriph_Driver\src\stm32f10x_rcc.c',
  'firmware\Drivers\STM32F10x_StdPeriph_Driver\src\stm32f10x_usart.c'
) | ForEach-Object { Get-Item -LiteralPath (Join-Path $repo $_) }
$sources = @($projectSources) + @($supportSources)
foreach ($source in $sources) {
  $object = Join-Path $build (($source.FullName.Substring($repo.Length + 1) -replace '[:\\/]', '_') + '.o')
  & $compiler -mcpu=cortex-m3 -mthumb -std=c11 -Wall -Wextra `
    -DSTM32F10X_MD -DUSE_STDPERIPH_DRIVER @includes -c $source.FullName -o $object
  if ($LASTEXITCODE -ne 0) { throw "ARM compile failed: $($source.FullName)" }
}
```

- [ ] **步骤 5：运行 BSP 编译检查**

运行：

```powershell
pwsh -File tools/check_firmware_compile.ps1
```

预期：所有 C 文件编译为对象文件，无未声明中断、DMA 通道或 GPIO 配置错误。

---

### 任务 7：连接 F32C 端口、命令响应和主循环

**文件：**
- 创建：`firmware/Core/Src/main.c`
- 修改：`firmware/App/Inc/arm_controller.h`
- 修改：`firmware/App/Src/arm_controller.c`
- 修改：`firmware/Core/Inc/stm32f10x_conf.h`

- [ ] **步骤 1：实现电机端口适配器**

在 `main.c` 中为肩、肘分别创建上下文：

```c
typedef struct {
    bsp_motor_t bus;
    uint8_t motor_id;
} f32c_motor_context_t;
```

每个 `arm_motor_port_t` 回调都调用 `f32c_protocol` 组帧，再调用 `bsp_motor_send()`。肩关节绑定 USART2，肘关节绑定 USART3。即使串口独立，仍保留逻辑 ID 1 和 2，便于日志和反馈校验。

- [ ] **步骤 2：实现主循环事件流**

`main()` 的循环顺序固定为：

```c
for (;;) {
    now_ms = bsp_time_now_ms();
    handle_pc_lines(now_ms);
    handle_motor_frames(BSP_MOTOR_SHOULDER, ARM_JOINT_SHOULDER, now_ms);
    handle_motor_frames(BSP_MOTOR_ELBOW, ARM_JOINT_ELBOW, now_ms);
    arm_controller_tick(&controller, now_ms);
    publish_pending_events();
}
```

`handle_motor_frames()` 只接受 BCC 正确、ID 与对应电机一致、类型为总转角的反馈；将 `value / 10.0f` 转成电机角，再应用方向和零点偏置后注入控制器。

- [ ] **步骤 3：实现命令到控制器的映射**

映射规则：

- `ENABLE` → `arm_controller_enable()`；
- `DISABLE` → `arm_controller_disable()`；
- `GOTO X Y` → `arm_controller_goto()`；
- `STOP` → `arm_controller_stop()`；
- `ZERO PREPARE` / `ZERO CONFIRM` → 对应零位函数；
- `STATUS` → 正运动学计算当前坐标并输出状态；
- `HELP` → 输出命令列表。

输出禁止使用浮点格式化。角度和坐标先转换为 `0.1` 单位的整数，再以整数部分和绝对小数位输出，避免 Keil 浮点 `printf` 体积和配置问题。

- [ ] **步骤 4：实现周期反馈请求调度**

控制器每 `50 ms` 请求一次两路总转角反馈，肩、肘请求错开至少 `5 ms`。使能过程和零位确认后可立即请求反馈。不得在中断中发送完整协议帧。

- [ ] **步骤 5：运行全部主机测试和 ARM 编译检查**

运行：

```powershell
pwsh -File tools/run_host_tests.ps1
pwsh -File tools/check_firmware_compile.ps1
```

预期：四个主机测试通过，所有固件 C 文件通过 ARM 编译检查。

---

### 任务 8：创建 Keil 工程并完成最终验证文档

**文件：**
- 创建：`firmware/MDK-ARM/ArmController.uvprojx`
- 创建：`firmware/MDK-ARM/ArmController.uvoptx`
- 修改：`README.md`
- 创建：`docs/bringup-checklist.md`

- [ ] **步骤 1：创建 Keil 工程**

工程目标固定为 `STM32F103C8`，定义：

```text
STM32F10X_MD,USE_STDPERIPH_DRIVER
```

包含路径：

```text
../App/Inc
../BSP/Inc
../Core/Inc
../CMSIS
../Drivers/STM32F10x_StdPeriph_Driver/inc
```

只加入实际使用的标准外设源文件：

```text
misc.c
stm32f10x_dma.c
stm32f10x_gpio.c
stm32f10x_rcc.c
stm32f10x_usart.c
```

同时加入 CMSIS、Core、BSP 和 App 的全部所需源文件。输出目录设为 `firmware/MDK-ARM/Objects`，该目录已由 `.gitignore` 忽略。

- [ ] **步骤 2：编写实机启动检查单**

`docs/bringup-checklist.md` 必须按以下顺序要求操作者确认：

1. 电机电源关闭，万用表确认 STM32、电机、USB-TTL 共地；
2. 确认 USART2 接肩关节、USART3 接肘关节，TX/RX 交叉；
3. 机械臂保持空载，运动范围无人和障碍物；
4. 首次只发送 `STATUS`、`ENABLE`，确认两路反馈在线；
5. 人工伸直后执行 `ZERO PREPARE`、`ZERO CONFIRM`；
6. 先测试 `GOTO 280 0`，再测试 `GOTO 200 80`；
7. 验证非法坐标 `GOTO 400 0` 返回 `ERR UNREACHABLE`；
8. 运动中发送第二条 `GOTO`，确认返回 `ERR BUSY`；
9. 断开任一路 RX，确认约 200 ms 后两电机失能；
10. 完成 100 次空载目标循环并记录重复误差。

- [ ] **步骤 3：更新 README 使用说明**

补充：

- Keil 打开路径 `firmware/MDK-ARM/ArmController.uvprojx`；
- 主机测试命令 `pwsh -File tools/run_host_tests.ps1`；
- ARM 编译检查命令 `pwsh -File tools/check_firmware_compile.ps1`；
- 烧录、串口命令示例和零位操作顺序；
- 明确软件失能不能替代物理断电。

- [ ] **步骤 4：执行完整验证**

运行：

```powershell
pwsh -File tools/run_host_tests.ps1
pwsh -File tools/check_firmware_compile.ps1
$markers = @('TO' + 'DO', 'T' + 'BD', 'FIX' + 'ME', '待' + '定', '占位' + '符')
rg -n ($markers -join '|') README.md docs firmware tests tools
git diff --check
git status --short
```

预期：

- 四个主机测试全部通过；
- ARM C 源文件全部编译成功；
- `rg` 返回退出码 1，表示未发现未完成标记；
- `git diff --check` 无输出；
- `git status --short` 只显示本计划范围内的新建或修改文件。

- [ ] **步骤 5：执行实机验收**

严格按照 `docs/bringup-checklist.md` 操作，记录以下证据：

- 两路电机反馈更新时间均小于 200 ms；
- `(303.88, 0)` 解算接近 `(0°, 0°)`；
- `(151.94, 151.94)` 可到达且反馈误差不超过 `1°`；
- 任一路通信中断后两个电机都进入失能；
- 100 次目标循环无死锁、无意外逆解翻转。

实机证据未完成前，只能声明“代码和离线测试完成”，不能声明机械臂整体验收通过。

---

## 规格覆盖自检

| 规格要求 | 对应任务 |
| --- | --- |
| STM32F103 + 三路串口 | 任务 6、7、8 |
| 双电机独立 USART2/USART3 | 任务 6、7 |
| F32C 使能、模式、速度、位置、反馈、零位 | 任务 2、5、7 |
| `L1=L2=151.94 mm` 正逆运动学 | 任务 3 |
| 肩 `±90°`、肘 `±150°` 限位 | 任务 3、5 |
| 最近有效逆解 | 任务 3 |
| `ENABLE/GOTO/STATUS/STOP/ZERO/HELP` | 任务 4、7 |
| 上电失能、忙状态、反馈超时、运动超时 | 任务 5 |
| 单圈零点 + 多圈累计转角清零 | 任务 2、5 |
| 默认 5 RPM、1° 容差 | 任务 3、5 |
| 主机测试、ARM 编译检查、实机验收 | 任务 1～8 |

该计划不包含笛卡尔直线插补、夹爪、视觉、示教、无线通信或图形上位机，符合首版 YAGNI 范围。
