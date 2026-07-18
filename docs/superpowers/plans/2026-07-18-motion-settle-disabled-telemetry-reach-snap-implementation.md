# 机械臂稳态保护、失能遥测与最大半径吸附实现计划

> **面向 AI 代理的工作者：** 在当前工作区内联执行；用户明确要求不使用子代理或 worktree。步骤使用复选框跟踪，不提交现有未提交改动。

**目标：** 实现分级运动完成、失能角度轮询和最大半径吸附，并保持现有硬故障保护。

**架构：** 固件控制器负责精确到位、软误差稳定窗口和失能反馈调度；主循环只负责把完成类型转换为串口响应。网页在逆解前规范化点击目标，并解析软误差警告用于展示。

**技术栈：** STM32F103 C、F32C 串口协议、原生 ES Modules、Node.js 测试。

---

### 任务 1：用主机测试复现分级到位行为

**文件：**
- 修改：`tests/host/test_arm_controller.c`

- [ ] 增加测试：目标关节误差约 2.9° 时，进入软误差范围不足 500 ms 仍为 `MOVING`。
- [ ] 增加测试：连续保持 500 ms 后转为 `READY`，电机未调用 `disable`。
- [ ] 增加测试：离开 3° 范围后软稳定计时重置。
- [ ] 增加测试：误差超过 3° 并超过 10 秒后进入 `FAULT 6` 且两个电机失能。
- [ ] 运行 `pwsh -NoProfile -File tools\run_host_tests.ps1`，确认新增测试因当前逻辑失败。

### 任务 2：实现分级到位和完成类型

**文件：**
- 修改：`firmware/App/Inc/arm_config.h`
- 修改：`firmware/App/Inc/arm_controller.h`
- 修改：`firmware/App/Src/arm_controller.c`
- 修改：`firmware/Core/Src/main.c`

- [ ] 添加 `ARM_SETTLED_TOLERANCE_DEG 3.0f` 和 `ARM_SETTLE_DURATION_MS 500u`。
- [ ] 在控制器中记录软稳定开始时间、是否正在软稳定和最近运动完成类型。
- [ ] 精确误差内立即完成；软误差范围连续 500 ms 后完成；离开范围重置计时。
- [ ] 大误差超过 10 秒仍调用现有 `enter_fault(...MOTION_TIMEOUT)`。
- [ ] 主循环分别输出 `OK REACHED` 和 `WARN SETTLED_WITH_ERROR`。
- [ ] 运行 `pwsh -NoProfile -File tools\run_host_tests.ps1`，确认分级到位测试通过。

### 任务 3：用主机测试定义失能反馈行为

**文件：**
- 修改：`tests/host/test_arm_controller.c`

- [ ] 增加测试：`DISABLED` 状态达到 100 ms 时两个电机各请求一次角度。
- [ ] 增加测试：失能状态长时间没有反馈不会进入 `FAULT`。
- [ ] 增加测试：`ZERO CONFIRM` 后下一次 tick 立即请求新零点角度。
- [ ] 运行 `pwsh -NoProfile -File tools\run_host_tests.ps1`，确认新增测试因当前禁用态提前返回而失败。

### 任务 4：实现失能角度轮询

**文件：**
- 修改：`firmware/App/Inc/arm_config.h`
- 修改：`firmware/App/Src/arm_controller.c`

- [ ] 添加 `ARM_DISABLED_FEEDBACK_PERIOD_MS 100u`。
- [ ] 在 `DISABLED` 和 `ZERO_PENDING` 中周期请求角度，但跳过反馈超时故障检查。
- [ ] `ZERO CONFIRM` 后把下一反馈时间设置为当前时刻。
- [ ] 保持使能和运动状态的 50 ms 请求周期及 200 ms 超时不变。
- [ ] 运行 `pwsh -NoProfile -File tools\run_host_tests.ps1`，确认全部主机测试通过。

### 任务 5：用 Web 测试定义最大半径吸附

**文件：**
- 修改：`tests/web/arm-kinematics.test.mjs`
- 修改：`tests/web/app-logic.test.mjs`

- [ ] 测试半径 `303.88 mm` 的目标保持不变且可逆解为 `J2≈0°`。
- [ ] 测试半径超出 `10 mm` 时投影到 `303.88 mm`。
- [ ] 测试半径超出 `20 mm` 以上时仍返回不可达。
- [ ] 测试下半平面不会被吸附到上半圆。
- [ ] 运行 `node --test tests/web/*.test.mjs`，确认新增测试失败。

### 任务 6：实现目标规范化和吸附提示

**文件：**
- 修改：`web/arm-config.mjs`
- 修改：`web/app-logic.mjs`
- 修改：`web/app.mjs`
- 修改：`web/index.html`
- 修改：`web/styles.css`

- [ ] 配置最大半径吸附距离 `20 mm`。
- [ ] 新增纯函数，把轻微超出半径的目标沿原方向投影到最大圆周。
- [ ] 点击处理使用投影后的目标做逆解和发送。
- [ ] 浮动确认框显示吸附提示及投影后的实际坐标。
- [ ] 运行全部 Web 测试并确认通过。

### 任务 7：实现稳态误差网页警告

**文件：**
- 修改：`tests/web/serial-protocol.test.mjs`
- 修改：`tests/web/control-state.test.mjs`
- 修改：`web/serial-protocol.mjs`
- 修改：`web/control-state.mjs`
- 修改：`web/app.mjs`
- 修改：`web/index.html`
- 修改：`web/styles.css`

- [ ] 先测试 `WARN SETTLED_WITH_ERROR` 被解析为独立事件。
- [ ] 测试控制状态保存警告，并在新运动或精确到位时清除。
- [ ] 实现解析、状态归约和黄色警告展示。
- [ ] 运行全部 Web 测试并确认通过。

### 任务 8：文档、构建与烧录

**文件：**
- 修改：`README.md`
- 修改：`docs/bringup-checklist.md`

- [ ] 记录分级到位、失能遥测和外圈吸附行为。
- [ ] 运行 `pwsh -NoProfile -File tools\run_host_tests.ps1`。
- [ ] 运行 `pwsh -NoProfile -File tools\run_web_tests.ps1`。
- [ ] 运行 `pwsh -NoProfile -File tools\build_cubeide.ps1 -Configuration Release`。
- [ ] 运行 `git diff --check`。
- [ ] 运行 `pwsh -NoProfile -File tools\flash_stlink.ps1`，确认下载校验和 MCU Reset 成功。
- [ ] 不自动发送运动指令；把实机精度分析作为下一阶段任务。
