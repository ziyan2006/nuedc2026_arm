# 失能状态零位标定实现计划

> **面向 AI 代理的工作者：** 必需子技能：使用 superpowers:executing-plans 逐任务实现此计划。步骤使用复选框（`- [ ]`）语法来跟踪进度。

**目标：** 允许用户在电机失能、可人工转动时完成零位标定，标定后仍保持失能并由用户手动使能。

**架构：** 固件状态机只允许从 `ARM_STATE_DISABLED` 进入 `ARM_STATE_ZERO_PENDING`，确认后发送两个电机的零点与多圈清零命令并直接回到 `ARM_STATE_DISABLED`。前端只在新鲜、无故障的 `DISABLED` 状态开放“准备标定”，在 `ZERO_PENDING` 的 10 秒窗口开放“确认标定”，收到 `ZEROED` 后显示失能状态。

**技术栈：** C11 主机测试、STM32F103 固件、JavaScript ES modules、Node.js test runner、Web Serial。

---

### 任务 1：固件失能标定状态机

**文件：**
- 修改：`tests/host/test_arm_controller.c`
- 修改：`firmware/App/Src/arm_controller.c`

- [ ] **步骤 1：编写失败的固件测试**

将零位测试改为从 `ARM_STATE_DISABLED` 调用 `arm_controller_zero_prepare()`，断言进入 `ARM_STATE_ZERO_PENDING`；确认后断言两个电机各收到一次 `set_zero` 和 `clear_turns`，最终状态为 `ARM_STATE_DISABLED`，且没有调用 `enable`、位置模式、速度配置或反馈请求。

- [ ] **步骤 2：运行测试验证失败**

运行：`pwsh -NoProfile -File tools/run_host_tests.ps1`

预期：控制器在 `DISABLED` 下准备标定返回 `ARM_RESULT_INVALID_STATE`，测试失败。

- [ ] **步骤 3：实现最小固件修改**

在 `arm_controller_zero_prepare()` 中只接受 `ARM_STATE_DISABLED`。在 `arm_controller_zero_confirm()` 超时时回到 `ARM_STATE_DISABLED`；成功发送两台电机的 `set_zero` 与 `clear_turns` 后清除反馈有效标记并直接回到 `ARM_STATE_DISABLED`，不进入 `ARM_STATE_ENABLING`，不调用 `request_feedback()`。

- [ ] **步骤 4：运行固件测试验证通过**

运行：`pwsh -NoProfile -File tools/run_host_tests.ps1`

预期：全部固件主机测试通过。

### 任务 2：串口完成消息同步

**文件：**
- 修改：`firmware/Core/Src/main.c`

- [ ] **步骤 1：调整确认命令响应**

`ZERO CONFIRM` 成功后立即回复 `OK ZEROED\r\n`，不设置 `awaiting_zero_result`，不等待 `ENABLING -> READY` 状态迁移。保留普通 `ENABLE` 完成时的 `OK ENABLED`。

- [ ] **步骤 2：编译固件对象**

运行仓库现有 ARM 固件对象编译检查命令。

预期：编译成功且无新增警告。

### 任务 3：前端失能标定权限

**文件：**
- 修改：`tests/web/control-state.test.mjs`
- 修改：`web/control-state.mjs`
- 修改：`web/app.mjs`

- [ ] **步骤 1：编写失败的前端测试**

断言新鲜且无故障的 `DISABLED` 状态允许 `zeroPrepare`；`READY` 不允许 `zeroPrepare`；`ZERO_PENDING` 在截止时间内只允许 `zeroConfirm`，不允许选点或确认运动。

- [ ] **步骤 2：运行测试验证失败**

运行：`pwsh -NoProfile -File tools/run_web_tests.ps1`

预期：`DISABLED` 的 `zeroPrepare` 断言失败。

- [ ] **步骤 3：实现前端状态同步**

将 `zeroPrepare` 权限改为安全的 `DISABLED` 状态。收到 `OK ZEROED` 后立即把 `controllerState` 归一化为 `DISABLED`，清除倒计时并请求一次 `STATUS`。`ZERO_PENDING` 继续保留 10 秒确认窗口。

- [ ] **步骤 4：运行前端测试验证通过**

运行：`pwsh -NoProfile -File tools/run_web_tests.ps1`

预期：全部 Web 测试通过。

### 任务 4：文档与完整验证

**文件：**
- 修改：`README.md`
- 修改：`docs/bringup-checklist.md`

- [ ] **步骤 1：更新操作说明**

明确写出“先失能、人工摆直、准备标定、确认标定、再手动使能”，并强调标定不会自动运动。

- [ ] **步骤 2：运行完整验证**

依次运行固件主机测试、Web 测试、固件对象编译检查、静态服务器冒烟测试和 `git diff --check`。

预期：所有命令退出码为 0。
