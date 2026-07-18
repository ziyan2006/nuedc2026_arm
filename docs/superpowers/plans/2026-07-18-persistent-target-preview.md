# 目标虚线持久显示实现计划

> **面向 AI 代理的工作者：** 必需子技能：使用 superpowers:subagent-driven-development（推荐）或 superpowers:executing-plans 逐任务实现此计划。步骤使用复选框（`- [ ]`）语法来跟踪进度。

**目标：** 让网页在机械臂到达目标后继续保留最后目标虚线，同时禁止重复确认。

**架构：** 由 `control-state.mjs` 保留目标坐标并关闭目标有效标志；`app.mjs` 不再在完成事件中清除预览 DOM。现有取消、断开和安全命令继续负责显式清除。

**技术栈：** 原生 JavaScript、Node.js 测试运行器、SVG 工作区。

---

### 任务 1：定义运动完成后的目标状态

**文件：**
- 修改：`tests/web/control-state.test.mjs`
- 修改：`web/control-state.mjs`

- [ ] **步骤 1：编写失败测试**

验证 `reached` 和 `settled-with-error` 保留 `pendingTarget`，并将 `targetValid` 设为 `false`。

- [ ] **步骤 2：运行测试验证失败**

运行：`node --test tests/web/control-state.test.mjs`

- [ ] **步骤 3：最小化修改 reducer**

删除两个完成事件中对 `pendingTarget` 的清空，只保留 `targetValid: false` 和现有警告状态更新。

- [ ] **步骤 4：运行测试验证通过**

运行：`node --test tests/web/control-state.test.mjs`

### 任务 2：保留工作区虚线 DOM

**文件：**
- 修改：`tests/web/app-logic.test.mjs`
- 修改：`web/app.mjs`

- [ ] **步骤 1：编写失败测试**

验证完成事件分支只请求 `STATUS`，不调用 `resetTargetDisplay()`。

- [ ] **步骤 2：运行测试验证失败**

运行：`node --test tests/web/app-logic.test.mjs`

- [ ] **步骤 3：删除完成事件的预览清除**

保留 `sendCommand('STATUS')`，移除 `resetTargetDisplay()`。

- [ ] **步骤 4：运行完整 Web 测试**

运行：`tools/run_web_tests.ps1`

### 任务 3：浏览器验证

**文件：**
- 不修改文件。

- [ ] **步骤 1：选择并确认一个目标**

确认运动中虚线保持显示。

- [ ] **步骤 2：模拟或等待完成事件**

确认到达后虚线仍显示，确认按钮禁用，取消按钮可用。

- [ ] **步骤 3：选择新目标并取消**

确认新目标替换旧虚线，取消后虚线清除。
