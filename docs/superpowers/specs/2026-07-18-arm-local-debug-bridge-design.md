# 机械臂本机调试桥设计

## 目标

在浏览器页面已经通过 Web Serial 独占串口时，允许本机 Codex 通过 HTTP 接口提交机械臂命令、读取串口事件和查询页面状态。调试命令必须复用页面现有的 `SerialSession`，不能由服务器再次打开串口。

该功能只用于本机开发调试，不在页面中增加按钮、状态栏或其他可见 UI。

## 非目标

- 不把串口所有权从浏览器迁移到 PowerShell 服务器。
- 不替换现有 Web Serial 连接流程。
- 不增加远程网络访问能力。
- 不修改 STM32 文本命令协议。
- 不限制合法的机械臂命令种类，包括 `ENABLE`、`GOTO`、`ZERO` 和 `PID SAVE`。

## 总体架构

调试桥由两个隐藏组件组成：

1. `tools/start_arm_ui.ps1` 中的本机 HTTP 调试服务。
2. 页面内部的 `web/debug-bridge.mjs`。

数据流：

```text
Codex / PowerShell
    |
    | POST /__debug/command
    v
本机 HTTP 服务命令队列
    |
    | GET /__debug/next
    v
页面 debug-bridge.mjs
    |
    | sendCommand()
    v
现有 SerialSession -> COM11 -> STM32
    |
    | line / error / connection state
    v
页面 debug-bridge.mjs
    |
    | POST /__debug/event
    v
本机 HTTP 服务事件缓冲区
    |
    | GET /__debug/events
    v
Codex / PowerShell
```

## 串口所有权

- 浏览器仍然是串口的唯一所有者。
- HTTP 服务不得调用 `System.IO.Ports.SerialPort`。
- 调试桥必须调用页面现有的 `sendCommand()`，从而复用 `CommandWriter` 的排队、去重和优先级行为。
- `STOP` 和 `DISABLE` 继续使用现有优先级规则，不创建第二套命令队列。
- 页面未连接串口时不得领取调试命令。

## 运行时会话文件

一键启动服务器成功后生成：

```text
build/arm-debug-session.json
```

内容格式：

```json
{
  "baseUrl": "http://localhost:8765",
  "token": "随机令牌",
  "pid": 12345,
  "createdAt": "2026-07-18T12:34:56.000Z"
}
```

要求：

- 令牌至少包含 128 位随机信息。
- 文件使用 UTF-8 无 BOM。
- 启动新服务时覆盖同端口的旧会话信息。
- 服务器正常退出时删除会话文件。
- `build/` 保持为生成物目录，不提交运行时会话文件。

## HTTP 鉴权和网络边界

- 服务只使用现有 `localhost` 前缀，不新增外网监听地址。
- 除同源页面初始化使用的 `/__debug/bootstrap` 外，所有 `/__debug/*` 请求必须携带请求头：

```text
X-Arm-Debug-Token: <token>
```

- 令牌缺失或错误时返回 `403`。
- 调试接口不返回 CORS 允许头，避免普通网页跨源调用。
- 静态文件请求保持现有行为，不要求令牌。

### `GET /__debug/bootstrap`

该端点只用于同源页面初始化，不要求请求头令牌，返回：

```json
{
  "token": "随机令牌",
  "heartbeatMs": 1000,
  "pollMs": 200
}
```

端点不发送任何 CORS 允许头，因此其他来源的网页无法通过浏览器读取响应。令牌不是操作系统级秘密；它的目标是阻止普通网页通过跨源请求直接调用高风险调试命令。本机进程仍以会话文件作为稳定入口。

## 外部调试 API

### `GET /__debug/state`

返回调试桥和页面状态：

```json
{
  "server": "ready",
  "pageOnline": true,
  "serialConnected": true,
  "controllerState": "DISABLED",
  "fault": 0,
  "lastHeartbeatAt": "2026-07-18T12:35:10.000Z",
  "lastEventSequence": 42,
  "pendingCommands": 0
}
```

页面心跳超过 3 秒未更新时，`pageOnline` 为 `false`；串口状态不得继续报告为已连接。

### `POST /__debug/command`

请求：

```json
{
  "command": "PID GET SHOULDER"
}
```

校验：

- `command` 必须是非空字符串。
- 去除首尾空格后长度不得超过固件单行命令限制。
- 禁止 `CR` 和 `LF`，防止一次请求注入多条命令。
- 不设置命令种类白名单。

成功响应：

```json
{
  "id": "cmd-000001",
  "status": "queued",
  "eventSequence": 42,
  "expiresAt": "2026-07-18T12:35:40.000Z"
}
```

命令 30 秒内没有被页面领取时标记为 `expired`，不会在页面重新连接后补发过期命令。

### `GET /__debug/events?after=<sequence>`

返回指定序号之后的事件，最多返回最近 200 条：

```json
{
  "events": [
    {
      "sequence": 43,
      "type": "command-dispatched",
      "commandId": "cmd-000001",
      "command": "PID GET SHOULDER",
      "timestamp": "2026-07-18T12:35:11.000Z"
    },
    {
      "sequence": 44,
      "type": "serial-line",
      "line": "PID JOINT=SHOULDER SPEED_KP=10 SPEED_KI=0 POSITION_KP=50 POSITION_KI=5",
      "event": {
        "kind": "pid",
        "joint": "SHOULDER"
      },
      "timestamp": "2026-07-18T12:35:11.120Z"
    }
  ],
  "lastSequence": 44
}
```

事件类型至少包括：

- `command-queued`
- `command-dispatched`
- `command-rejected`
- `command-expired`
- `serial-line`
- `serial-error`
- `serial-connected`
- `serial-disconnected`
- `page-heartbeat`

## 页面内部 API

以下接口供 `debug-bridge.mjs` 使用，同样要求令牌：

### `POST /__debug/heartbeat`

页面每 1 秒发送一次：

```json
{
  "clientId": "page-随机标识",
  "serialConnected": true,
  "controllerState": "DISABLED",
  "fault": 0
}
```

### `GET /__debug/next?clientId=<id>`

- 页面仅在 `serialConnected=true` 时轮询。
- 每次最多领取一条未过期命令。
- 返回命令后立即从待领取队列移除，避免重复执行。
- 没有命令时返回 `204 No Content`。

### `POST /__debug/event`

页面上报命令分发、串口行和串口错误。服务端分配单调递增的事件序号，忽略客户端提供的序号。

## 页面集成

新增 `web/debug-bridge.mjs`，职责如下：

- 启动时从同源 `/__debug/bootstrap` 获取调试配置，不把令牌写入 HTML 或静态 JavaScript。
- 生成页面级 `clientId`。
- 周期上报连接状态和控制器状态。
- 串口已连接时轮询下一条调试命令。
- 调用 `sendCommand(command)`，不直接访问 `SerialSession.writer`。
- 将现有 `session` 的 `line` 和 `error` 事件同步上报。
- 页面卸载时停止轮询，不尝试阻塞式关闭请求。

`web/app.mjs` 提供给调试桥的最小依赖：

```text
sendCommand(command, options)
getState()
isSerialConnected()
```

调试桥不访问 DOM，不在页面渲染任何状态。

## 多页面和并发

- 只有报告 `serialConnected=true` 的页面可以领取命令。
- Web Serial 本身保证同一串口只能由一个页面持有，因此正常情况下只有一个页面符合条件。
- 如果多个页面同时报告已连接，服务器只允许最近一次成功心跳的页面领取命令。
- 外部调用方可以连续提交多条命令；服务器保持 FIFO 顺序。
- 页面仍通过 `CommandWriter` 串行写入，不并发调用串口 writer。

## 故障处理

- 页面离线：命令保持排队，直到过期；状态接口返回 `pageOnline=false`。
- 串口未连接：页面不领取命令；状态接口返回 `serialConnected=false`。
- 页面拒绝排队：上报 `command-rejected`，包含原因。
- 串口写入失败：沿用现有 `SerialSession` 错误处理，同时上报 `serial-error`。
- 服务器重启：旧令牌失效，旧命令和事件不恢复。
- 调试桥内部错误不得影响现有 UI 和 Web Serial 控制流程。

## 测试策略

### PowerShell 服务测试

- 未携带令牌访问调试接口返回 `403`。
- 正确令牌可以查询状态和提交命令。
- 含换行、空命令和超长命令返回 `400`。
- FIFO 命令领取和 30 秒过期行为正确。
- 事件序号单调递增，`after` 过滤正确。
- 现有静态文件、MIME 类型和路径穿越保护保持通过。
- 服务退出后会话文件被删除。

### 浏览器模块测试

- 串口未连接时不领取命令。
- 串口连接后领取一条命令并调用注入的 `sendCommand()`。
- `sendCommand()` 返回 `false` 时上报拒绝事件。
- 串口行和错误事件会被正确序列化和上报。
- 心跳包含最新控制器状态和故障码。
- 网络接口失败时不影响现有串口会话。

### 回归测试

- 现有主机测试全部通过。
- 现有网页测试全部通过。
- 一键启动 smoke test 同时验证调试 API。
- 实机验证页面连接 `COM11` 后，通过 HTTP 接口执行：

```text
STATUS
DISABLE
PID GET SHOULDER
PID SET SHOULDER SPEED KI 0
```

并确认外部进程不再尝试直接打开 `COM11`。

## 验收标准

- 页面持有 `COM11` 时，Codex 能通过 HTTP 接口发送全部固件单行命令。
- 命令经过现有 `SerialSession`，不会出现第二个串口所有者。
- Codex 能查询页面在线状态、串口连接状态和最新机械臂状态。
- Codex 能读取 TX、RX 和错误事件。
- 页面上不出现任何调试接口 UI。
- 未持有随机令牌的请求不能使用调试接口。
- 调试桥故障不破坏现有手动控制页面。
