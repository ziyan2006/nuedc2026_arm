# 机械臂本机调试桥实现计划

> **面向 AI 代理的工作者：** 必需子技能：使用 superpowers:subagent-driven-development（推荐）或 superpowers:executing-plans 逐任务实现此计划。步骤使用复选框（`- [ ]`）语法来跟踪进度。本项目未获得创建提交的授权，因此计划中的验证完成后不执行 `git commit`。

**目标：** 在网页持有 Web Serial 串口时，通过隐藏的本机 HTTP API 提交全部机械臂命令并读取状态、TX、RX 和错误事件，且不产生第二个串口所有者。

**架构：** PowerShell 一键启动服务保存令牌、命令 FIFO、页面心跳和事件环形缓冲区；隐藏的 `debug-bridge.mjs` 在串口已连接时领取命令，并通过现有 `sendCommand()` 和 `SerialSession` 执行。外部调用方通过 `tools/arm_debug.ps1` 读取运行时会话文件并调用 HTTP API。

**技术栈：** Windows PowerShell 5.1、`.NET HttpListener`、原生 JavaScript ES Modules、Web Serial、Node.js 内置测试运行器。

---

## 文件结构

- 创建 `tools/arm_debug_server.psm1`：无 HTTP 依赖的调试状态、队列、令牌和事件操作。
- 修改 `tools/start_arm_ui.ps1`：生成运行时会话文件，增加 `/__debug/*` 路由并清理会话。
- 创建 `tools/arm_debug.ps1`：Codex 使用的本机调试命令行入口。
- 创建 `web/debug-bridge.mjs`：隐藏页面桥，负责 bootstrap、心跳、命令领取和事件上报。
- 修改 `web/app.mjs`：把现有 `sendCommand()`、状态和串口事件接入调试桥。
- 创建 `tests/web/debug-server-state.test.ps1`：测试 PowerShell 状态模块。
- 创建 `tests/web/debug-bridge.test.mjs`：测试页面桥逻辑。
- 修改 `tests/web/start-ui-smoke.ps1`：测试真实 HTTP API、鉴权、队列和会话清理。
- 修改 `tests/web/app-logic.test.mjs`：验证页面集成点存在且不增加 DOM 依赖。
- 修改 `tools/run_web_tests.ps1`：同时运行 PowerShell 和 Node 网页测试。
- 修改 `README.md`：记录隐藏接口和 `tools/arm_debug.ps1` 用法。

### 任务 1：实现可测试的调试状态模块

**文件：**
- 创建：`tests/web/debug-server-state.test.ps1`
- 创建：`tools/arm_debug_server.psm1`

- [ ] **步骤 1：编写失败的状态模块测试**

创建 `tests/web/debug-server-state.test.ps1`，覆盖命令 FIFO、过期、事件序号、心跳和活动客户端选择：

```powershell
$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
Import-Module (Join-Path $repoRoot 'tools\arm_debug_server.psm1') -Force

function Assert-Equal($Expected, $Actual, [string]$Message) {
    if ($Expected -ne $Actual) {
        throw "$Message. Expected=$Expected Actual=$Actual"
    }
}

$now = [DateTimeOffset]::Parse('2026-07-18T12:00:00Z')
$state = New-ArmDebugState -Token 'test-token' -Now $now
$queued = Add-ArmDebugCommand -State $state -Command 'STATUS' -Now $now
Assert-Equal 'cmd-000001' $queued.id 'First command id'
Assert-Equal 1 $state.Commands.Count 'Queued command count'

Update-ArmDebugHeartbeat -State $state -ClientId 'page-a' `
    -SerialConnected $true -ControllerState 'DISABLED' -Fault 0 -Now $now
$taken = Take-ArmDebugCommand -State $state -ClientId 'page-a' -Now $now
Assert-Equal 'STATUS' $taken.command 'FIFO command'

$event = Add-ArmDebugEvent -State $state -Type 'serial-line' `
    -Payload @{ line = 'STATUS DISABLED FAULT=0' } -Now $now
Assert-Equal 1 $event.sequence 'First event sequence'
Assert-Equal 1 (Get-ArmDebugEvents -State $state -After 0).Count 'Event count'

Add-ArmDebugCommand -State $state -Command 'HELP' -Now $now | Out-Null
Remove-ExpiredArmDebugCommands -State $state -Now $now.AddSeconds(31)
Assert-Equal 0 $state.Commands.Count 'Expired command removal'

$snapshot = Get-ArmDebugSnapshot -State $state -Now $now.AddSeconds(4)
Assert-Equal $false $snapshot.pageOnline 'Stale page heartbeat'
```

- [ ] **步骤 2：运行测试并确认缺少模块**

运行：

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File tests\web\debug-server-state.test.ps1
```

预期：FAIL，提示找不到 `tools/arm_debug_server.psm1` 或 `New-ArmDebugState`。

- [ ] **步骤 3：实现最小状态模块**

在 `tools/arm_debug_server.psm1` 中导出：

```powershell
function New-ArmDebugState {
    param([string]$Token, [DateTimeOffset]$Now)
    [pscustomobject]@{
        Token = $Token
        Commands = [Collections.ArrayList]::new()
        Events = [Collections.ArrayList]::new()
        Clients = @{}
        NextCommandId = 1
        NextEventSequence = 1
        CreatedAt = $Now
    }
}

function Add-ArmDebugCommand {
    param($State, [string]$Command, [DateTimeOffset]$Now)
    $item = [pscustomobject]@{
        id = 'cmd-{0:D6}' -f $State.NextCommandId
        command = $Command
        queuedAt = $Now
        expiresAt = $Now.AddSeconds(30)
    }
    $State.NextCommandId++
    [void]$State.Commands.Add($item)
    return $item
}
```

同时实现：

```text
Update-ArmDebugHeartbeat
Get-ArmDebugActiveClient
Take-ArmDebugCommand
Remove-ExpiredArmDebugCommands
Add-ArmDebugEvent
Get-ArmDebugEvents
Get-ArmDebugSnapshot
New-ArmDebugToken
```

实现约束：

- `Take-ArmDebugCommand` 只允许最近心跳、串口已连接的客户端领取。
- 命令 30 秒后过期，并添加 `command-expired` 事件。
- 事件只保留最近 200 条。
- 心跳超过 3 秒后状态快照报告页面离线。
- `New-ArmDebugToken` 使用 `RNGCryptoServiceProvider` 生成 32 字节随机数并编码为 64 位十六进制字符串，兼容 Windows PowerShell 5.1。

- [ ] **步骤 4：运行状态模块测试确认通过**

运行：

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File tests\web\debug-server-state.test.ps1
```

预期：退出码 `0`，无异常输出。

### 任务 2：给一键启动服务器增加调试 API

**文件：**
- 修改：`tests/web/start-ui-smoke.ps1`
- 修改：`tools/start_arm_ui.ps1`

- [ ] **步骤 1：扩展 HTTP smoke test**

在现有服务器启动检查后增加：

```powershell
$sessionPath = Join-Path $repoRoot 'build\arm-debug-session.json'
if (-not (Test-Path -LiteralPath $sessionPath)) {
    throw 'Debug session file missing'
}
$session = Get-Content -LiteralPath $sessionPath -Raw | ConvertFrom-Json
$headers = @{ 'X-Arm-Debug-Token' = $session.token }

try {
    Invoke-RestMethod "http://localhost:$port/__debug/state" -ErrorAction Stop | Out-Null
    throw 'Unauthenticated debug state unexpectedly succeeded'
}
catch {
    if ($_.Exception.Response.StatusCode.value__ -ne 403) { throw }
}

$bootstrap = Invoke-RestMethod "http://localhost:$port/__debug/bootstrap"
if ($bootstrap.token -ne $session.token) {
    throw 'Bootstrap token mismatch'
}

$queued = Invoke-RestMethod "http://localhost:$port/__debug/command" `
    -Method Post -Headers $headers -ContentType 'application/json' `
    -Body '{"command":"STATUS"}'
if ($queued.status -ne 'queued') { throw 'Command was not queued' }

Invoke-RestMethod "http://localhost:$port/__debug/heartbeat" `
    -Method Post -Headers $headers -ContentType 'application/json' `
    -Body '{"clientId":"test-page","serialConnected":true,"controllerState":"DISABLED","fault":0}' | Out-Null

$next = Invoke-RestMethod "http://localhost:$port/__debug/next?clientId=test-page" -Headers $headers
if ($next.command -ne 'STATUS') { throw 'Queued command was not delivered' }

Invoke-RestMethod "http://localhost:$port/__debug/event" `
    -Method Post -Headers $headers -ContentType 'application/json' `
    -Body '{"type":"serial-line","line":"STATUS DISABLED FAULT=0"}' | Out-Null
$events = Invoke-RestMethod "http://localhost:$port/__debug/events?after=0" -Headers $headers
if ($events.events.Count -lt 1) { throw 'Debug event missing' }
```

在 `finally` 停止服务后增加会话文件删除断言。

- [ ] **步骤 2：运行 smoke test 确认 API 不存在**

运行：

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File tests\web\start-ui-smoke.ps1
```

预期：FAIL，提示会话文件缺失或 `/__debug/bootstrap` 返回 `404`。

- [ ] **步骤 3：在启动脚本中生成会话和路由请求**

修改 `tools/start_arm_ui.ps1`：

```powershell
Import-Module (Join-Path $PSScriptRoot 'arm_debug_server.psm1') -Force
$token = New-ArmDebugToken
$debugState = New-ArmDebugState -Token $token -Now ([DateTimeOffset]::UtcNow)
$sessionPath = Join-Path $repoRoot 'build\arm-debug-session.json'
[IO.Directory]::CreateDirectory((Split-Path -Parent $sessionPath)) | Out-Null
$sessionJson = [pscustomobject]@{
    baseUrl = $prefix.TrimEnd('/')
    token = $token
    pid = $PID
    createdAt = [DateTimeOffset]::UtcNow.ToString('o')
} | ConvertTo-Json
[IO.File]::WriteAllText($sessionPath, $sessionJson, [Text.UTF8Encoding]::new($false))
```

增加短小的响应帮助函数：

```text
Write-JsonResponse
Write-EmptyResponse
Read-JsonRequest
Test-DebugToken
Write-DebugError
```

路由顺序必须先匹配 `/__debug/*`，再进入现有静态文件逻辑。实现以下方法约束：

```text
GET  /__debug/bootstrap
GET  /__debug/state
POST /__debug/command
GET  /__debug/events
POST /__debug/heartbeat
GET  /__debug/next
POST /__debug/event
```

`POST /__debug/command` 使用以下校验：

```powershell
$command = [string]$body.command
$command = $command.Trim()
if ([string]::IsNullOrWhiteSpace($command) -or
    $command.Length -gt 95 -or
    $command.Contains("`r") -or $command.Contains("`n")) {
    Write-DebugError -Context $context -StatusCode 400 -Code 'INVALID_COMMAND'
    continue
}
```

`finally` 中无论退出原因都删除 `$sessionPath`，但只在文件中的 `pid` 仍等于当前 `$PID` 时删除，避免旧服务器删除新服务器会话。

- [ ] **步骤 4：运行 HTTP smoke test 确认通过**

运行：

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File tests\web\start-ui-smoke.ps1
```

预期：退出码 `0`；静态页面、MIME、路径穿越、鉴权、命令、事件和清理检查全部通过。

### 任务 3：实现隐藏页面调试桥

**文件：**
- 创建：`tests/web/debug-bridge.test.mjs`
- 创建：`web/debug-bridge.mjs`

- [ ] **步骤 1：编写失败的页面桥测试**

测试使用注入式 `fetchImpl`，不访问真实网络：

```javascript
import assert from 'node:assert/strict';
import test from 'node:test';
import { DebugBridge } from '../../web/debug-bridge.mjs';

test('disconnected page sends heartbeat but does not claim commands', async () => {
  const requests = [];
  const bridge = new DebugBridge({
    fetchImpl: async (url, options = {}) => {
      requests.push({ url, options });
      if (url.endsWith('/__debug/bootstrap')) {
        return Response.json({ token: 'token', heartbeatMs: 1000, pollMs: 200 });
      }
      return new Response(null, { status: 204 });
    },
  });

  await bridge.start({
    sendCommand: () => true,
    getState: () => ({ controllerState: 'DISABLED', fault: 0 }),
    isSerialConnected: () => false,
  });
  await bridge.runHeartbeatOnce();
  await bridge.pollOnce();

  assert.equal(requests.some(({ url }) => url.includes('/__debug/heartbeat')), true);
  assert.equal(requests.some(({ url }) => url.includes('/__debug/next')), false);
  bridge.stop();
});

test('connected page dispatches one command through injected sendCommand', async () => {
  const sent = [];
  const bridge = makeBridgeWithNextCommand({ id: 'cmd-000001', command: 'STATUS' });
  await bridge.start({
    sendCommand: (command) => { sent.push(command); return true; },
    getState: () => ({ controllerState: 'DISABLED', fault: 0 }),
    isSerialConnected: () => true,
  });
  await bridge.pollOnce();
  assert.deepEqual(sent, ['STATUS']);
  assert.equal(bridge.postedEvents.at(-1).type, 'command-dispatched');
  bridge.stop();
});
```

另外覆盖：

- `sendCommand()` 返回 `false` 时上报 `command-rejected`。
- `publishLine()` 保留原始行和解析事件。
- `publishError()` 上报错误消息。
- bootstrap 或事件 POST 失败时不抛出到应用主流程。
- `stop()` 清除定时器。

- [ ] **步骤 2：运行测试确认模块缺失**

运行：

```powershell
node --test tests\web\debug-bridge.test.mjs
```

预期：FAIL，提示找不到 `web/debug-bridge.mjs`。

- [ ] **步骤 3：实现 `DebugBridge`**

公开类接口：

```javascript
export class DebugBridge {
  constructor({
    fetchImpl = globalThis.fetch.bind(globalThis),
    setTimeoutImpl = globalThis.setTimeout.bind(globalThis),
    clearTimeoutImpl = globalThis.clearTimeout.bind(globalThis),
    randomUUID = () => crypto.randomUUID(),
  } = {}) {}

  async start({ sendCommand, getState, isSerialConnected }) {}
  stop() {}
  async runHeartbeatOnce() {}
  async pollOnce() {}
  async publishLine(detail, state) {}
  async publishError(error, state) {}
  async publishConnection(connected, state) {}
}
```

实现要求：

- `start()` 首先 GET `/__debug/bootstrap`，之后保存令牌和轮询周期。
- 所有受保护请求添加 `X-Arm-Debug-Token`。
- `pollOnce()` 只在 `isSerialConnected()` 为真时请求 `/__debug/next`。
- 收到命令后调用注入的 `sendCommand(command)`。
- 网络错误只记录在实例的 `lastError`，不得向外抛出未处理 Promise rejection。
- 定时任务使用递归 `setTimeout`，避免请求执行时间长于周期时重叠。
- 模块不读取 DOM，不产生 UI。

- [ ] **步骤 4：运行页面桥测试确认通过**

运行：

```powershell
node --test tests\web\debug-bridge.test.mjs
```

预期：全部测试 PASS。

### 任务 4：把调试桥接入现有页面

**文件：**
- 修改：`tests/web/app-logic.test.mjs`
- 修改：`web/app.mjs`

- [ ] **步骤 1：添加失败的页面集成源代码测试**

在 `tests/web/app-logic.test.mjs` 中读取 `web/app.mjs` 并断言：

```javascript
assert.match(source, /import \{ DebugBridge \} from '\.\/debug-bridge\.mjs';/);
assert.match(source, /const debugBridge = new DebugBridge\(\);/);
assert.match(source, /debugBridge\.publishLine/);
assert.match(source, /debugBridge\.publishError/);
assert.match(source, /debugBridge\.publishConnection/);
assert.match(source, /debugBridge\.start/);
assert.doesNotMatch(source, /debugBridge.*appendChild|debugBridge.*innerHTML/);
```

- [ ] **步骤 2：运行测试确认集成不存在**

运行：

```powershell
node --test tests\web\app-logic.test.mjs
```

预期：FAIL，缺少 `DebugBridge` import 或调用。

- [ ] **步骤 3：最小化修改 `web/app.mjs`**

增加：

```javascript
import { DebugBridge } from './debug-bridge.mjs';

const debugBridge = new DebugBridge();
```

在连接成功和断开后分别调用：

```javascript
void debugBridge.publishConnection(true, state);
void debugBridge.publishConnection(false, state);
```

在 `session` 的 `line` 处理完成、`setState(nextState)` 之后调用：

```javascript
void debugBridge.publishLine(detail, nextState);
```

在 `session` 的 `error` 处理中调用：

```javascript
void debugBridge.publishError(detail, state);
```

页面初始化末尾启动：

```javascript
void debugBridge.start({
  sendCommand,
  getState: () => state,
  isSerialConnected: () => session.connected,
});
```

`beforeunload` 中先调用 `debugBridge.stop()`，再断开串口。

- [ ] **步骤 4：运行页面集成和全部 Node 测试**

运行：

```powershell
node --test tests\web\app-logic.test.mjs tests\web\debug-bridge.test.mjs
```

预期：全部 PASS，且现有页面结构测试不要求新增元素。

### 任务 5：增加 Codex 本机命令行助手

**文件：**
- 创建：`tools/arm_debug.ps1`
- 修改：`tests/web/start-ui-smoke.ps1`

- [ ] **步骤 1：先在 smoke test 中调用不存在的助手**

服务器运行且 token 文件存在时增加：

```powershell
$stateJson = & powershell.exe -NoProfile -ExecutionPolicy Bypass `
    -File (Join-Path $repoRoot 'tools\arm_debug.ps1') -State
if ($LASTEXITCODE -ne 0) { throw 'arm_debug.ps1 -State failed' }
$cliState = $stateJson | ConvertFrom-Json
if ($cliState.server -ne 'ready') { throw 'Unexpected CLI state' }
```

- [ ] **步骤 2：运行 smoke test 确认助手缺失**

运行：

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File tests\web\start-ui-smoke.ps1
```

预期：FAIL，提示找不到 `tools/arm_debug.ps1`。

- [ ] **步骤 3：实现 `tools/arm_debug.ps1`**

参数：

```powershell
[CmdletBinding(DefaultParameterSetName = 'Command')]
param(
    [Parameter(ParameterSetName = 'Command', Mandatory)]
    [string]$Command,
    [Parameter(ParameterSetName = 'State', Mandatory)]
    [switch]$State,
    [Parameter(ParameterSetName = 'Events', Mandatory)]
    [switch]$Events,
    [int]$After = 0,
    [ValidateRange(0, 30)]
    [int]$WaitSeconds = 2,
    [string]$SessionPath
)
```

行为：

- 默认会话路径为 `build/arm-debug-session.json`。
- `-State` 输出 `/__debug/state` 的原始 JSON。
- `-Events -After N` 输出 `/__debug/events?after=N` 的原始 JSON。
- `-Command` 提交命令，记录响应中的 `eventSequence`，在 `WaitSeconds` 内每 100 ms 轮询事件；检测到新事件后继续等待 300 ms 静默期，再输出包含提交信息和事件数组的 JSON。
- 所有请求携带会话文件中的令牌。
- 会话文件不存在、服务器不可达或页面离线时，以非零退出码和明确错误结束。
- 不直接打开串口。

- [ ] **步骤 4：运行 smoke test 确认助手可用**

运行：

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File tests\web\start-ui-smoke.ps1
```

预期：PASS，`arm_debug.ps1 -State` 能读取服务器状态。

### 任务 6：统一测试入口和文档

**文件：**
- 修改：`tools/run_web_tests.ps1`
- 修改：`README.md`

- [ ] **步骤 1：让网页测试入口运行 PowerShell 测试**

在 Node 测试之前执行：

```powershell
$powerShellTests = @(Get-ChildItem -LiteralPath 'tests\web' -File -Filter '*.test.ps1')
foreach ($test in $powerShellTests) {
    & powershell.exe -NoProfile -ExecutionPolicy Bypass -File $test.FullName
    if ($LASTEXITCODE -ne 0) {
        throw "PowerShell web test failed: $($test.Name)"
    }
}
```

保留现有 Node 测试发现逻辑。

- [ ] **步骤 2：更新 README 使用说明**

增加隐藏调试桥章节，包含：

```powershell
tools\arm_debug.ps1 -State
tools\arm_debug.ps1 -Command 'STATUS'
tools\arm_debug.ps1 -Command 'DISABLE'
tools\arm_debug.ps1 -Command 'PID GET SHOULDER' -WaitSeconds 3
tools\arm_debug.ps1 -Events -After 0
```

明确说明：

- 页面必须已运行并连接串口。
- 助手复用页面串口，不应再使用 `System.IO.Ports.SerialPort` 打开 `COM11`。
- 接口允许所有固件单行命令，包括运动和永久保存命令。
- API 不显示在 UI 中，仅绑定本机并使用随机令牌。

- [ ] **步骤 3：运行完整网页测试**

运行：

```powershell
tools\run_web_tests.ps1
```

预期：PowerShell 状态测试、HTTP smoke test 和全部 Node 测试通过，失败数为 `0`。

### 任务 7：完整回归和实机验收

**文件：**
- 验证：`tools/start_arm_ui.ps1`
- 验证：`tools/arm_debug.ps1`
- 验证：现有浏览器页面与 `COM11`

- [ ] **步骤 1：运行固件主机测试和网页测试**

运行：

```powershell
tools\run_host_tests.ps1
tools\run_web_tests.ps1
```

预期：所有测试退出码为 `0`，Node 输出 `fail 0`。

- [ ] **步骤 2：启动页面并检查会话文件**

运行：

```powershell
tools\start_arm_ui.ps1
```

在另一个终端运行：

```powershell
Get-Content build\arm-debug-session.json
tools\arm_debug.ps1 -State
```

预期：会话文件包含当前服务 PID 和随机令牌；页面尚未连接时状态明确报告 `serialConnected=false`。

- [ ] **步骤 3：页面连接 COM11 后执行无运动调试命令**

运行：

```powershell
tools\arm_debug.ps1 -Command 'STATUS' -WaitSeconds 2
tools\arm_debug.ps1 -Command 'DISABLE' -WaitSeconds 2
tools\arm_debug.ps1 -Command 'PID GET SHOULDER' -WaitSeconds 3
```

预期：

- 命令响应中出现 `command-dispatched`。
- 事件中出现对应 `STATUS`、`OK DISABLED` 和 `PID JOINT=SHOULDER` 行。
- 页面保持唯一串口所有者，不出现 `Access to COM11 is denied`。

- [ ] **步骤 4：验证全命令接口但不自动运动**

向 API 提交 `HELP` 并确认返回完整命令帮助；检查服务端代码不存在命令类型白名单。`ENABLE`、`GOTO`、`ZERO` 和 `PID SAVE` 的实机动作仅在用户明确要求时执行，不作为自动测试动作。

- [ ] **步骤 5：停止服务并验证清理**

关闭服务器窗口或按 `Ctrl+C`，然后运行：

```powershell
Test-Path build\arm-debug-session.json
```

预期：返回 `False`。

---

## 完成标准

- `tools/arm_debug.ps1 -Command 'STATUS'` 能在页面持有 `COM11` 时收到串口事件。
- 外部调试过程不再直接打开 `COM11`。
- 页面没有新增可见元素。
- 调试 API 支持全部固件单行命令。
- 令牌鉴权、命令校验、过期、事件缓冲和会话清理测试通过。
- 现有主机和网页回归测试全部通过。
