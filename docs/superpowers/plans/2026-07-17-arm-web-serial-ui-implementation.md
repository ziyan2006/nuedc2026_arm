# 二自由度机械臂 Web 串口控制台实现计划

> **面向 AI 代理的工作者：** 必需子技能：使用 superpowers:subagent-driven-development（推荐）或 superpowers:executing-plans 逐任务实现此计划。步骤使用复选框（`- [ ]`）语法来跟踪进度。

**目标：** 构建一个可在 Windows 上一键启动、通过 Web Serial 控制 STM32F103 二自由度机械臂、支持工作区点击预览和实时姿态显示的本地网页控制台。

**架构：** 页面使用原生 ES Modules、HTML、CSS 和 SVG。纯函数模块负责运动学、协议解析、状态联锁与画布坐标转换，Web Serial 会话模块负责单 writer、读取循环和优先级发送；PowerShell `HttpListener` 仅在本机提供静态文件并打开浏览器。运行时不依赖 Node，Node 仅用于 `node:test` 自动化测试。

**技术栈：** Windows PowerShell 5.1、HTML5、CSS3、JavaScript ES Modules、SVG、Web Serial API、Node.js 内置 `node:test`。

---

## 文件结构

| 文件 | 职责 |
| --- | --- |
| `web/index.html` | 页面结构、控制按钮、工作区 SVG、状态和日志容器 |
| `web/styles.css` | 三栏布局、状态颜色、按钮联锁和响应式样式 |
| `web/arm-config.mjs` | 连杆、关节限制、串口参数和轮询周期 |
| `web/arm-kinematics.mjs` | 正逆运动学、候选解筛选和最近姿态选择 |
| `web/serial-protocol.mjs` | 字节流分行、状态行和响应行解析 |
| `web/control-state.mjs` | 状态模型、状态过期判断和按钮权限 |
| `web/serial-session.mjs` | Web Serial 生命周期、读取循环和优先级发送 |
| `web/workspace-view.mjs` | SVG 工作区、坐标转换和姿态绘制 |
| `web/app.mjs` | DOM 绑定、轮询调度和模块编排 |
| `tests/web/*` | Web 单元测试与本地服务器冒烟测试 |
| `tools/run_web_tests.ps1` | 查找 Node 并运行 Web 测试 |
| `tools/start_arm_ui.ps1` | 本地静态服务器和浏览器启动 |
| `start_ui.bat` | Windows 双击入口 |

### 任务 1：建立 Web 测试入口与集中配置

**文件：**
- 创建：`web/arm-config.mjs`
- 创建：`tests/web/arm-config.test.mjs`
- 创建：`tools/run_web_tests.ps1`

- [ ] **步骤 1：编写配置失败测试**

```javascript
// tests/web/arm-config.test.mjs
import test from 'node:test';
import assert from 'node:assert/strict';
import { ARM_CONFIG } from '../../web/arm-config.mjs';

test('configuration matches firmware', () => {
  assert.equal(ARM_CONFIG.link1Mm, 151.94);
  assert.equal(ARM_CONFIG.link2Mm, 151.94);
  assert.deepEqual(ARM_CONFIG.shoulderDeg, { min: -90, max: 90 });
  assert.deepEqual(ARM_CONFIG.elbowDeg, { min: -150, max: 150 });
  assert.equal(ARM_CONFIG.serial.baudRate, 115200);
  assert.deepEqual(ARM_CONFIG.polling, { movingMs: 200, idleMs: 500, hiddenMs: 1000 });
});
```

- [ ] **步骤 2：创建测试运行脚本并验证失败**

```powershell
# tools/run_web_tests.ps1
[CmdletBinding()]
param([string]$NodePath)
$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path -Parent $PSScriptRoot
if ([string]::IsNullOrWhiteSpace($NodePath)) {
    $command = Get-Command node.exe -ErrorAction SilentlyContinue
    $NodePath = if ($null -ne $command) { $command.Source } else {
        Join-Path $env:USERPROFILE '.cache\codex-runtimes\codex-primary-runtime\dependencies\node\bin\node.exe'
    }
}
if (-not (Test-Path -LiteralPath $NodePath -PathType Leaf)) {
    throw "Node.js not found. Pass -NodePath explicitly. Checked: $NodePath"
}
Push-Location $repoRoot
try {
    $tests = Get-ChildItem -LiteralPath 'tests\web' -File -Filter '*.test.mjs' | Select-Object -ExpandProperty FullName
    if ($tests.Count -eq 0) { throw 'No Web test files found' }
    & $NodePath --test @tests
    if ($LASTEXITCODE -ne 0) { throw "Web tests failed: $LASTEXITCODE" }
} finally { Pop-Location }
```

运行：`pwsh -NoProfile -File tools/run_web_tests.ps1`

预期：FAIL，包含 `ERR_MODULE_NOT_FOUND` 和 `web/arm-config.mjs`。

- [ ] **步骤 3：实现最小配置模块**

```javascript
// web/arm-config.mjs
export const ARM_CONFIG = Object.freeze({
  link1Mm: 151.94,
  link2Mm: 151.94,
  shoulderDeg: Object.freeze({ min: -90, max: 90 }),
  elbowDeg: Object.freeze({ min: -150, max: 150 }),
  serial: Object.freeze({ baudRate: 115200 }),
  polling: Object.freeze({ movingMs: 200, idleMs: 500, hiddenMs: 1000 }),
  staleAfterMs: 1500,
  telemetryMismatchMm: 5,
  workspace: Object.freeze({ paddingMm: 24, sampleStepDeg: 2 }),
});
```

- [ ] **步骤 4：运行测试验证通过**

运行：`pwsh -NoProfile -File tools/run_web_tests.ps1`

预期：1 个测试 PASS，退出码 `0`。

- [ ] **步骤 5：提交**

```powershell
git add web/arm-config.mjs tests/web/arm-config.test.mjs tools/run_web_tests.ps1
git commit -m "test: 建立机械臂前端测试入口"
```

### 任务 2：实现正逆运动学与目标预检查

**文件：**
- 创建：`web/arm-kinematics.mjs`
- 创建：`tests/web/arm-kinematics.test.mjs`

- [ ] **步骤 1：编写运动学失败测试**

```javascript
// tests/web/arm-kinematics.test.mjs
import test from 'node:test';
import assert from 'node:assert/strict';
import { forwardKinematics, solveTarget } from '../../web/arm-kinematics.mjs';
const close = (a, b, t = 0.02) => assert.ok(Math.abs(a - b) <= t, `${a} != ${b}`);

test('straight arm reaches 303.88 mm', () => {
  const pose = forwardKinematics(0, 0);
  close(pose.elbow.x, 151.94); close(pose.elbow.y, 0);
  close(pose.end.x, 303.88); close(pose.end.y, 0);
});

test('solver rejects unreachable and joint-limit targets', () => {
  assert.equal(solveTarget(304, 0, { j1: 0, j2: 0 }).reason, 'UNREACHABLE');
  assert.equal(solveTarget(-250, 0, { j1: 0, j2: 0 }).reason, 'JOINT_LIMIT');
});

test('solver selects solution nearest current joints', () => {
  const result = solveTarget(151.94, 151.94, { j1: 5, j2: 80 });
  assert.equal(result.reachable, true);
  close(result.selected.j1, 0, 0.1); close(result.selected.j2, 90, 0.1);
});
```

- [ ] **步骤 2：运行测试验证失败**

运行：`pwsh -NoProfile -File tools/run_web_tests.ps1`

预期：FAIL，包含 `web/arm-kinematics.mjs`。

- [ ] **步骤 3：实现运动学模块**

```javascript
// web/arm-kinematics.mjs
import { ARM_CONFIG } from './arm-config.mjs';
const D2R = Math.PI / 180, R2D = 180 / Math.PI, EPS = 1e-6;
const within = (v, r) => v >= r.min - EPS && v <= r.max + EPS;

export function forwardKinematics(j1Deg, j2Deg) {
  const j1 = j1Deg * D2R, j12 = (j1Deg + j2Deg) * D2R;
  const elbow = { x: ARM_CONFIG.link1Mm * Math.cos(j1), y: ARM_CONFIG.link1Mm * Math.sin(j1) };
  return { elbow, end: {
    x: elbow.x + ARM_CONFIG.link2Mm * Math.cos(j12),
    y: elbow.y + ARM_CONFIG.link2Mm * Math.sin(j12),
  }};
}

export function inverseCandidates(x, y) {
  const l1 = ARM_CONFIG.link1Mm, l2 = ARM_CONFIG.link2Mm;
  const cosine = (x*x + y*y - l1*l1 - l2*l2) / (2*l1*l2);
  if (cosine < -1-EPS || cosine > 1+EPS) return [];
  const magnitude = Math.acos(Math.max(-1, Math.min(1, cosine)));
  return [magnitude, -magnitude].map((j2) => ({
    j1: (Math.atan2(y, x) - Math.atan2(l2*Math.sin(j2), l1+l2*Math.cos(j2))) * R2D,
    j2: j2 * R2D,
  }));
}

export function solveTarget(x, y, current) {
  const raw = inverseCandidates(x, y);
  if (!raw.length) return { reachable:false, reason:'UNREACHABLE', candidates:[], selected:null };
  const candidates = raw.filter(({j1,j2}) => within(j1, ARM_CONFIG.shoulderDeg) && within(j2, ARM_CONFIG.elbowDeg))
    .sort((a,b) => Math.abs(a.j1-current.j1)+Math.abs(a.j2-current.j2)-Math.abs(b.j1-current.j1)-Math.abs(b.j2-current.j2));
  if (!candidates.length) return { reachable:false, reason:'JOINT_LIMIT', candidates:[], selected:null };
  return { reachable:true, reason:null, candidates, selected:candidates[0] };
}
```

- [ ] **步骤 4：运行测试验证通过并提交**

```powershell
pwsh -NoProfile -File tools/run_web_tests.ps1
git add web/arm-kinematics.mjs tests/web/arm-kinematics.test.mjs
git commit -m "feat: 添加前端机械臂运动学"
```

### 任务 3：实现串口分行与固件响应解析

**文件：**
- 创建：`web/serial-protocol.mjs`
- 创建：`tests/web/serial-protocol.test.mjs`

- [ ] **步骤 1：编写协议失败测试**

```javascript
// tests/web/serial-protocol.test.mjs
import test from 'node:test';
import assert from 'node:assert/strict';
import { LineDecoder, parseFirmwareLine } from '../../web/serial-protocol.mjs';

test('decoder handles split and joined CR LF', () => {
  const decoder = new LineDecoder();
  assert.deepEqual(decoder.push('STATUS REA'), []);
  assert.deepEqual(decoder.push('DY\r\nOK REACHED\nERR BUSY\r'), ['STATUS READY','OK REACHED','ERR BUSY']);
  assert.deepEqual(decoder.push('\n'), []);
});

test('status parser accepts arbitrary field order', () => {
  assert.deepEqual(parseFirmwareLine('STATUS READY J2=12.1 X=302.0 FAULT=0 Y=10.3 J1=-4.1'), {
    kind:'status', state:'READY', j2:12.1, x:302, fault:0, y:10.3, j1:-4.1,
  });
});

test('moving reached error and unknown stay distinct', () => {
  assert.equal(parseFirmwareLine('OK MOVING X=200 Y=80 J1=-18.4 J2=92.3').kind, 'moving');
  assert.deepEqual(parseFirmwareLine('OK REACHED'), { kind:'reached' });
  assert.deepEqual(parseFirmwareLine('ERR JOINT_LIMIT'), { kind:'error', code:'JOINT_LIMIT' });
  assert.deepEqual(parseFirmwareLine('boot text'), { kind:'unknown', raw:'boot text' });
});
```

- [ ] **步骤 2：运行测试验证失败**

运行：`pwsh -NoProfile -File tools/run_web_tests.ps1`

预期：FAIL，包含 `web/serial-protocol.mjs`。

- [ ] **步骤 3：实现分行器和响应解析器**

```javascript
// web/serial-protocol.mjs
const NUMBER_FIELDS = new Set(['X','Y','J1','J2','FAULT']);

export class LineDecoder {
  constructor() { this.buffer=''; this.skipLeadingLf=false; }
  push(text) {
    let chunk=String(text);
    if (this.skipLeadingLf && chunk.startsWith('\n')) chunk=chunk.slice(1);
    this.skipLeadingLf=false; this.buffer+=chunk;
    const lines=[];
    while (true) {
      const indexes=[this.buffer.indexOf('\r'),this.buffer.indexOf('\n')].filter((i)=>i>=0);
      if (!indexes.length) break;
      const index=Math.min(...indexes), ending=this.buffer[index];
      const line=this.buffer.slice(0,index).trim();
      this.buffer=this.buffer.slice(index+1);
      if (ending==='\r') {
        if (this.buffer.startsWith('\n')) this.buffer=this.buffer.slice(1);
        else if (!this.buffer.length) this.skipLeadingLf=true;
      }
      if (line) lines.push(line);
    }
    return lines;
  }
}

function parseFields(tokens) {
  const fields={};
  for (const token of tokens) {
    const [name,raw]=token.split('=',2);
    if (!NUMBER_FIELDS.has(name) || raw===undefined) continue;
    const value=Number(raw);
    if (Number.isFinite(value)) fields[name.toLowerCase()]=value;
  }
  return fields;
}

export function parseFirmwareLine(line) {
  const tokens=line.trim().split(/\s+/);
  if (tokens[0]==='STATUS' && tokens.length>=2) return { kind:'status', state:tokens[1], ...parseFields(tokens.slice(2)) };
  if (tokens[0]==='OK' && tokens[1]==='MOVING') return { kind:'moving', ...parseFields(tokens.slice(2)) };
  if (line==='OK REACHED') return { kind:'reached' };
  if (tokens[0]==='OK') return { kind:'ok', message:tokens.slice(1).join(' ') };
  if (tokens[0]==='ERR') return { kind:'error', code:tokens.slice(1).join(' ') };
  return { kind:'unknown', raw:line };
}
```

- [ ] **步骤 4：运行测试验证通过并提交**

```powershell
pwsh -NoProfile -File tools/run_web_tests.ps1
git add web/serial-protocol.mjs tests/web/serial-protocol.test.mjs
git commit -m "feat: 解析机械臂串口状态"
```

### 任务 4：实现状态模型与按钮安全联锁

**文件：**
- 创建：`web/control-state.mjs`
- 创建：`tests/web/control-state.test.mjs`

- [ ] **步骤 1：编写联锁失败测试**

```javascript
// tests/web/control-state.test.mjs
import test from 'node:test';
import assert from 'node:assert/strict';
import { createControlState, reduceFirmwareEvent, derivePermissions } from '../../web/control-state.mjs';

test('unconnected UI only allows connect', () => {
  const p=derivePermissions(createControlState(),0);
  assert.equal(p.connect,true); assert.equal(p.status,false); assert.equal(p.confirmTarget,false);
});

test('fresh READY status permits a valid target', () => {
  let state={...createControlState(), connected:true, pendingTarget:{x:200,y:80}, targetValid:true};
  state=reduceFirmwareEvent(state,{kind:'status',state:'READY',x:200,y:80,j1:-18.4,j2:92.3,fault:0},1000);
  const p=derivePermissions(state,1200);
  assert.equal(p.selectTarget,true); assert.equal(p.confirmTarget,true); assert.equal(p.zeroPrepare,true);
});

test('moving fault and stale states preserve safety commands only', () => {
  for (const variant of [
    {controllerState:'MOVING',fault:0,lastStatusAt:1000},
    {controllerState:'READY',fault:1,lastStatusAt:1000},
    {controllerState:'READY',fault:0,lastStatusAt:0},
  ]) {
    const state={...createControlState(),connected:true,pendingTarget:{x:10,y:10},targetValid:true,...variant};
    const p=derivePermissions(state,2000);
    assert.equal(p.confirmTarget,false); assert.equal(p.stop,true); assert.equal(p.disable,true); assert.equal(p.status,true);
  }
});
```

- [ ] **步骤 2：运行测试验证失败**

运行：`pwsh -NoProfile -File tools/run_web_tests.ps1`

预期：FAIL，包含 `web/control-state.mjs`。

- [ ] **步骤 3：实现状态模型**

```javascript
// web/control-state.mjs
import { ARM_CONFIG } from './arm-config.mjs';
export function createControlState() {
  return { connected:false,controllerState:'UNKNOWN',fault:null,j1:null,j2:null,x:null,y:null,
    lastStatusAt:0,pendingTarget:null,targetValid:false,zeroConfirmUntil:0 };
}
export function reduceFirmwareEvent(state,event,now=Date.now()) {
  if (event.kind==='status') return {...state,controllerState:event.state,fault:event.fault??state.fault,
    j1:event.j1??state.j1,j2:event.j2??state.j2,x:event.x??state.x,y:event.y??state.y,lastStatusAt:now};
  if (event.kind==='moving') return {...state,controllerState:'MOVING'};
  if (event.kind==='reached') return {...state,pendingTarget:null,targetValid:false};
  return state;
}
export const isStatusFresh=(state,now=Date.now()) => state.lastStatusAt>0 && now-state.lastStatusAt<=ARM_CONFIG.staleAfterMs;
export function derivePermissions(state,now=Date.now()) {
  if (!state.connected) return {connect:true,disconnect:false,enable:false,disable:false,stop:false,status:false,
    selectTarget:false,confirmTarget:false,zeroPrepare:false,zeroConfirm:false,manualCommand:false};
  const fresh=isStatusFresh(state,now), safe=fresh&&state.fault===0, ready=safe&&state.controllerState==='READY';
  return {connect:false,disconnect:true,enable:fresh&&state.controllerState==='DISABLED',disable:true,stop:true,status:true,
    selectTarget:ready,confirmTarget:ready&&state.targetValid&&state.pendingTarget!==null,
    zeroPrepare:ready,zeroConfirm:ready&&now<=state.zeroConfirmUntil,manualCommand:true};
}
```

- [ ] **步骤 4：运行测试验证通过并提交**

```powershell
pwsh -NoProfile -File tools/run_web_tests.ps1
git add web/control-state.mjs tests/web/control-state.test.mjs
git commit -m "feat: 添加前端控制安全联锁"
```

### 任务 5：实现 Web Serial 会话和优先级写入

**文件：**
- 创建：`web/serial-session.mjs`
- 创建：`tests/web/serial-session.test.mjs`

- [ ] **步骤 1：编写发送调度失败测试**

```javascript
// tests/web/serial-session.test.mjs
import test from 'node:test';
import assert from 'node:assert/strict';
import { CommandWriter } from '../../web/serial-session.mjs';

test('STATUS never queues twice', async () => {
  const writes=[]; const writer=new CommandWriter(async b=>writes.push(new TextDecoder().decode(b)));
  assert.equal(writer.enqueue('STATUS',{dedupeKey:'status'}),true);
  assert.equal(writer.enqueue('STATUS',{dedupeKey:'status'}),false);
  await writer.whenIdle(); assert.deepEqual(writes,['STATUS\r\n']);
});

test('STOP removes pending normal commands', async () => {
  const writes=[]; let release; const gate=new Promise(r=>{release=r;});
  const writer=new CommandWriter(async b=>{writes.push(new TextDecoder().decode(b)); if(writes.length===1) await gate;});
  writer.enqueue('STATUS'); writer.enqueue('GOTO 200.0 80.0'); writer.enqueue('STOP',{priority:'stop'});
  release(); await writer.whenIdle(); assert.deepEqual(writes,['STATUS\r\n','STOP\r\n']);
});

test('DISABLE remains behind an already queued STOP', async () => {
  const writes=[];let release;const gate=new Promise(r=>{release=r;});
  const writer=new CommandWriter(async b=>{writes.push(new TextDecoder().decode(b));if(writes.length===1)await gate;});
  writer.enqueue('STATUS');writer.enqueue('STOP',{priority:'stop'});writer.enqueue('DISABLE',{priority:'disable'});
  release();await writer.whenIdle();assert.deepEqual(writes,['STATUS\r\n','STOP\r\n','DISABLE\r\n']);
});

test('write failure is reported and clears pending work', async () => {
  const errors=[];const writer=new CommandWriter(async()=>{throw new Error('write failed');},error=>errors.push(error.message));
  writer.enqueue('STATUS',{dedupeKey:'status'});await writer.whenIdle();
  assert.deepEqual(errors,['write failed']);assert.equal(writer.pendingKeys.size,0);assert.equal(writer.queue.length,0);
});
```

- [ ] **步骤 2：运行测试验证失败**

运行：`pwsh -NoProfile -File tools/run_web_tests.ps1`

预期：FAIL，包含 `web/serial-session.mjs`。

- [ ] **步骤 3：实现 `CommandWriter` 和 `SerialSession`**

```javascript
// web/serial-session.mjs
import { ARM_CONFIG } from './arm-config.mjs';
import { LineDecoder, parseFirmwareLine } from './serial-protocol.mjs';
export class CommandWriter {
  constructor(writeBytes,onError=()=>{}){this.writeBytes=writeBytes;this.onError=onError;this.queue=[];this.pendingKeys=new Set();this.running=false;this.idle=[];}
  enqueue(command,{priority='normal',dedupeKey=null}={}) {
    if(dedupeKey&&this.pendingKeys.has(dedupeKey)) return false;
    const item={command,priority,dedupeKey};
    if(priority==='stop'){this.queue=[item];this.pendingKeys.clear();}
    else if(priority==='disable'){const index=this.queue.findIndex(i=>i.priority!=='stop');if(index<0)this.queue.push(item);else this.queue.splice(index,0,item);}
    else this.queue.push(item);
    if(dedupeKey)this.pendingKeys.add(dedupeKey); void this.drain(); return true;
  }
  async drain(){if(this.running)return;this.running=true;try{while(this.queue.length){const i=this.queue.shift();
    await this.writeBytes(new TextEncoder().encode(`${i.command}\r\n`));if(i.dedupeKey)this.pendingKeys.delete(i.dedupeKey);}}
    catch(error){this.queue=[];this.pendingKeys.clear();this.onError(error);}
    finally{this.running=false;this.idle.splice(0).forEach(r=>r());}}
  whenIdle(){return !this.running&&!this.queue.length?Promise.resolve():new Promise(r=>this.idle.push(r));}
}
export class SerialSession extends EventTarget {
  async connect(port){if(this.port)throw new Error('Serial port is already open');this.port=port;
    await port.open({baudRate:ARM_CONFIG.serial.baudRate,dataBits:8,stopBits:1,parity:'none',flowControl:'none'});
    this.writer=port.writable.getWriter();this.commands=new CommandWriter(b=>this.writer.write(b),error=>this.dispatchEvent(new CustomEvent('error',{detail:error})));this.abort=new AbortController();
    this.readTask=this.readLoop().catch(error=>{if(!this.abort.signal.aborted)this.dispatchEvent(new CustomEvent('error',{detail:error}));});}
  async readLoop(){this.reader=this.port.readable.getReader();const decoder=new TextDecoder(),lines=new LineDecoder();try{while(!this.abort.signal.aborted){
    const {value,done}=await this.reader.read();if(done)break;for(const line of lines.push(decoder.decode(value,{stream:true})))
      this.dispatchEvent(new CustomEvent('line',{detail:{line,event:parseFirmwareLine(line)}}));}}
    finally{this.reader.releaseLock();this.reader=null;}}
  send(command,options){return this.commands.enqueue(command,options);}
  async disconnect(){if(!this.port)return;this.abort?.abort();await this.reader?.cancel().catch(()=>{});await this.readTask?.catch(()=>{});
    await this.commands?.whenIdle();this.writer?.releaseLock();await this.port.close();this.port=null;this.writer=null;this.commands=null;}
}
```

`navigator.serial` 的 USB `disconnect` 事件处理器必须调用 `session.disconnect()`，然后把应用状态重置为 `{ ...createControlState(), connected:false }`。`app.mjs` 监听 `SerialSession` 的 `error` 事件并执行同一清理路径，日志记录异常消息。

- [ ] **步骤 4：运行测试验证通过并提交**

```powershell
pwsh -NoProfile -File tools/run_web_tests.ps1
git add web/serial-session.mjs tests/web/serial-session.test.mjs
git commit -m "feat: 实现 Web Serial 会话调度"
```

### 任务 6：实现 SVG 工作区与坐标转换

**文件：**
- 创建：`web/workspace-view.mjs`
- 创建：`tests/web/workspace-view.test.mjs`

- [ ] **步骤 1：编写坐标转换失败测试**

```javascript
// tests/web/workspace-view.test.mjs
import test from 'node:test';
import assert from 'node:assert/strict';
import { createViewport, worldToScreen, screenToWorld, sampleReachablePoints } from '../../web/workspace-view.mjs';

test('world and screen coordinates round trip with inverted Y', () => {
  const viewport=createViewport(640,430);
  const screen=worldToScreen({x:120,y:80},viewport);
  const world=screenToWorld(screen,viewport);
  assert.ok(Math.abs(world.x-120)<0.001); assert.ok(Math.abs(world.y-80)<0.001);
  assert.ok(screen.y<viewport.originY);
});

test('reachable samples stay inside maximum radius', () => {
  const points=sampleReachablePoints(30);
  assert.ok(points.length>20);
  assert.ok(points.every(p=>Number.isFinite(p.x)&&Number.isFinite(p.y)));
  assert.ok(points.every(p=>Math.hypot(p.x,p.y)<=303.881));
});
```

- [ ] **步骤 2：运行测试验证失败**

运行：`pwsh -NoProfile -File tools/run_web_tests.ps1`

预期：FAIL，包含 `web/workspace-view.mjs`。

- [ ] **步骤 3：实现纯坐标函数**

```javascript
// web/workspace-view.mjs
import { ARM_CONFIG } from './arm-config.mjs';
import { forwardKinematics } from './arm-kinematics.mjs';
export function createViewport(width,height){const reach=ARM_CONFIG.link1Mm+ARM_CONFIG.link2Mm+ARM_CONFIG.workspace.paddingMm;
  return {width,height,scale:Math.min(width/(reach*2),height/(reach*2)),originX:width/2,originY:height/2};}
export const worldToScreen=({x,y},v)=>({x:v.originX+x*v.scale,y:v.originY-y*v.scale});
export const screenToWorld=({x,y},v)=>({x:(x-v.originX)/v.scale,y:(v.originY-y)/v.scale});
export function sampleReachablePoints(step=ARM_CONFIG.workspace.sampleStepDeg){const points=[];
  for(let j1=ARM_CONFIG.shoulderDeg.min;j1<=ARM_CONFIG.shoulderDeg.max;j1+=step)
    for(let j2=ARM_CONFIG.elbowDeg.min;j2<=ARM_CONFIG.elbowDeg.max;j2+=step) points.push(forwardKinematics(j1,j2).end);
  return points;}
```

- [ ] **步骤 4：实现 `WorkspaceView`**

在同一文件增加固定接口：

```javascript
export class WorkspaceView {
  constructor(svgElement) { this.svg=svgElement; this.buildLayers(); this.resize(); }
  make(name,attributes={},parent=this.svg) { const node=document.createElementNS('http://www.w3.org/2000/svg',name);
    for(const [key,value] of Object.entries(attributes))node.setAttribute(key,String(value));parent.append(node);return node; }
  buildLayers() {
    this.grid=this.make('g',{'aria-hidden':'true'});
    this.reachable=this.make('path',{fill:'#dcefe8',stroke:'#70aa95','stroke-width':1,opacity:.55});
    this.actualA=this.make('line',{stroke:'#f0a23b','stroke-width':12,'stroke-linecap':'round'});
    this.actualB=this.make('line',{stroke:'#f0a23b','stroke-width':12,'stroke-linecap':'round'});
    this.shoulder=this.make('circle',{r:12,fill:'#253246'});this.elbow=this.make('circle',{r:11,fill:'#ffd166',stroke:'#253246','stroke-width':3});
    this.end=this.make('circle',{r:9,fill:'#2f80ed'});this.previewA=this.make('line',{stroke:'#c73535','stroke-width':7,'stroke-dasharray':'8 6',opacity:.45});
    this.previewB=this.make('line',{stroke:'#c73535','stroke-width':7,'stroke-dasharray':'8 6',opacity:.45});
    this.target=this.make('circle',{r:8,fill:'none',stroke:'#c73535','stroke-width':3});this.clearPreview();
  }
  resize() { const box=this.svg.viewBox.baseVal;this.viewport=createViewport(box.width,box.height);this.renderGrid();this.renderReachableArea();
    const origin=worldToScreen({x:0,y:0},this.viewport);this.shoulder.setAttribute('cx',origin.x);this.shoulder.setAttribute('cy',origin.y); }
  renderGrid(){this.grid.replaceChildren();const reach=ARM_CONFIG.link1Mm+ARM_CONFIG.link2Mm;
    for(let value=-300;value<=300;value+=50){const verticalA=worldToScreen({x:value,y:-reach},this.viewport),verticalB=worldToScreen({x:value,y:reach},this.viewport);
      const horizontalA=worldToScreen({x:-reach,y:value},this.viewport),horizontalB=worldToScreen({x:reach,y:value},this.viewport);
      this.make('line',{x1:verticalA.x,y1:verticalA.y,x2:verticalB.x,y2:verticalB.y,stroke:value===0?'#657386':'#dfe5ec','stroke-width':value===0?1.5:1},this.grid);
      this.make('line',{x1:horizontalA.x,y1:horizontalA.y,x2:horizontalB.x,y2:horizontalB.y,stroke:value===0?'#657386':'#dfe5ec','stroke-width':value===0?1.5:1},this.grid);}}
  renderReachableArea(){this.reachable.setAttribute('d',sampleReachablePoints().map((p)=>{const s=worldToScreen(p,this.viewport);return `M${s.x.toFixed(1)} ${s.y.toFixed(1)}h.1`;}).join(' '));}
  eventToWorld(event) { const r=this.svg.getBoundingClientRect();return screenToWorld({x:(event.clientX-r.left)*this.viewport.width/r.width,y:(event.clientY-r.top)*this.viewport.height/r.height},this.viewport); }
  setLine(line,a,b){line.setAttribute('x1',a.x);line.setAttribute('y1',a.y);line.setAttribute('x2',b.x);line.setAttribute('y2',b.y);}
  renderActual(j1,j2) { const pose=forwardKinematics(j1,j2),o=worldToScreen({x:0,y:0},this.viewport),e=worldToScreen(pose.elbow,this.viewport),end=worldToScreen(pose.end,this.viewport);
    this.setLine(this.actualA,o,e);this.setLine(this.actualB,e,end);this.elbow.setAttribute('cx',e.x);this.elbow.setAttribute('cy',e.y);this.end.setAttribute('cx',end.x);this.end.setAttribute('cy',end.y); }
  renderPreview(target,joints) { const pose=forwardKinematics(joints.j1,joints.j2),o=worldToScreen({x:0,y:0},this.viewport),e=worldToScreen(pose.elbow,this.viewport),end=worldToScreen(pose.end,this.viewport),t=worldToScreen(target,this.viewport);
    this.setLine(this.previewA,o,e);this.setLine(this.previewB,e,end);this.target.setAttribute('cx',t.x);this.target.setAttribute('cy',t.y);
    for(const node of [this.previewA,this.previewB,this.target])node.removeAttribute('hidden'); }
  clearPreview() { for(const node of [this.previewA,this.previewB,this.target])node.setAttribute('hidden',''); }
}
```

`renderReachableArea()` 使用 `sampleReachablePoints()` 绘制低透明度点云或边界，不得只画完整圆形；`renderActual()` 和 `renderPreview()` 必须使用不同 SVG 图层和不同视觉样式。

- [ ] **步骤 5：运行测试验证通过并提交**

```powershell
pwsh -NoProfile -File tools/run_web_tests.ps1
git add web/workspace-view.mjs tests/web/workspace-view.test.mjs
git commit -m "feat: 绘制机械臂二维工作区"
```

### 任务 7：构建控制台页面和应用编排

**文件：**
- 创建：`web/index.html`
- 创建：`web/styles.css`
- 创建：`web/app.mjs`

- [ ] **步骤 1：创建页面语义结构**

`web/index.html` 必须包含以下稳定 ID：

```html
<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>二自由度机械臂控制台</title><link rel="stylesheet" href="./styles.css"></head><body>
<header class="topbar"><h1>机械臂控制台</h1><span id="connectionBadge">未连接</span></header>
<main class="console-grid">
  <aside class="control-panel">
    <button id="connectButton">连接串口</button><button id="disconnectButton">断开连接</button>
    <button id="enableButton">使能 ENABLE</button><button id="disableButton">失能 DISABLE</button>
    <button id="stopButton" class="danger">急停 STOP</button><button id="statusButton">刷新 STATUS</button>
    <section><h2>零位标定</h2><p>把当前伸直姿态定义为机械零位，不会自动运动。</p>
      <button id="zeroPrepareButton">准备标定</button><button id="zeroConfirmButton">确认标定</button><span id="zeroCountdown"></span></section>
  </aside>
  <section class="workspace-panel"><div class="workspace-heading"><h2>工作空间</h2><span id="targetReason"></span></div>
    <svg id="workspace" viewBox="0 0 760 540" role="img" aria-label="机械臂二维工作空间"></svg>
    <div class="target-controls"><output id="targetCoordinates">未选择目标</output><output id="targetJoints">预计角度 --</output>
      <button id="cancelTargetButton">取消目标</button><button id="confirmTargetButton" class="primary">确认前往</button></div></section>
  <aside class="status-panel"><div id="controllerState">UNKNOWN</div><div id="faultValue">FAULT --</div>
    <output id="j1Value">--°</output><output id="j2Value">--°</output><output id="xValue">-- mm</output><output id="yValue">-- mm</output><output id="elbowValue">--</output>
    <div id="telemetryWarning" role="status"></div>
    <form id="commandForm"><input id="commandInput" autocomplete="off" placeholder="STATUS"><button>发送</button></form>
    <button id="clearLogButton">清空日志</button><pre id="serialLog" aria-live="polite"></pre></aside>
</main><script type="module" src="./app.mjs"></script></body></html>
```

- [ ] **步骤 2：实现三栏和安全视觉样式**

```css
:root{color-scheme:light;font-family:"Segoe UI",sans-serif;background:#eef2f6;color:#172033}*{box-sizing:border-box}
body{margin:0;min-width:980px}.topbar{height:58px;display:flex;align-items:center;justify-content:space-between;padding:0 20px;background:#172033;color:white}
.topbar h1{margin:0;font-size:20px}.console-grid{display:grid;grid-template-columns:210px minmax(520px,1fr) 290px;gap:14px;padding:14px;min-height:calc(100vh - 58px)}
.control-panel,.workspace-panel,.status-panel{background:white;border:1px solid #d7dee8;border-radius:10px;padding:14px;box-shadow:0 4px 16px #17203312}
button{width:100%;margin:5px 0;padding:10px;border:1px solid #b8c2cf;border-radius:7px;background:#f7f9fb;font-weight:600;cursor:pointer}button:disabled{opacity:.42;cursor:not-allowed}
.primary{background:#246fde;color:white;border-color:#246fde}.danger{position:sticky;top:8px;background:#c73535;color:white;border-color:#c73535}
#workspace{width:100%;min-height:460px;border:1px solid #c9d3df;border-radius:8px;background:#f8fafc;touch-action:none}
.status-panel output{display:block;margin:6px 0;padding:10px;border-radius:7px;background:#eef3f8;font-size:18px;font-weight:700}
#serialLog{height:230px;overflow:auto;padding:10px;border-radius:7px;background:#141c28;color:#d7e3ef;white-space:pre-wrap}
@media(max-width:1180px){.console-grid{grid-template-columns:190px minmax(470px,1fr) 250px}}
```

- [ ] **步骤 3：实现 `app.mjs` 的单一状态更新路径**

```javascript
import { ARM_CONFIG } from './arm-config.mjs';
import { solveTarget, forwardKinematics } from './arm-kinematics.mjs';
import { createControlState, reduceFirmwareEvent, derivePermissions, isStatusFresh } from './control-state.mjs';
import { SerialSession } from './serial-session.mjs';
import { WorkspaceView } from './workspace-view.mjs';
let state=createControlState(), pollTimer=null, zeroTimer=null;
const session=new SerialSession(), view=new WorkspaceView(document.querySelector('#workspace'));
const byId=(id)=>document.getElementById(id);
const permissionButtons={disconnect:'disconnectButton',enable:'enableButton',disable:'disableButton',stop:'stopButton',status:'statusButton',
  selectTarget:'workspace',confirmTarget:'confirmTargetButton',zeroPrepare:'zeroPrepareButton',zeroConfirm:'zeroConfirmButton',manualCommand:'commandInput'};
function log(direction,text,kind='normal'){const line=document.createElement('div');line.className=`log-${kind}`;
  line.textContent=`${new Date().toLocaleTimeString()} ${direction} ${text}`;byId('serialLog').append(line);byId('serialLog').scrollTop=byId('serialLog').scrollHeight;}
function setState(next){state=next;render();schedulePoll();}
function render(){const p=derivePermissions(state);byId('connectButton').disabled=!p.connect;
  for(const [permission,id] of Object.entries(permissionButtons))byId(id).toggleAttribute('disabled',!p[permission]);
  const fresh=isStatusFresh(state),stale=state.connected&&state.lastStatusAt>0&&!fresh;byId('connectionBadge').classList.toggle('stale',stale);
  byId('connectionBadge').textContent=!state.connected?'未连接':state.lastStatusAt===0?'等待状态':stale?'状态过期':'已连接';byId('controllerState').textContent=state.controllerState;
  byId('faultValue').textContent=`FAULT ${state.fault??'--'}`;byId('j1Value').textContent=Number.isFinite(state.j1)?`${state.j1.toFixed(1)}°`:'--°';
  byId('j2Value').textContent=Number.isFinite(state.j2)?`${state.j2.toFixed(1)}°`:'--°';byId('xValue').textContent=Number.isFinite(state.x)?`${state.x.toFixed(1)} mm`:'-- mm';
  byId('yValue').textContent=Number.isFinite(state.y)?`${state.y.toFixed(1)} mm`:'-- mm';
  if(Number.isFinite(state.j1)&&Number.isFinite(state.j2)){view.renderActual(state.j1,state.j2);const e=forwardKinematics(state.j1,state.j2).elbow;
    const calculated=forwardKinematics(state.j1,state.j2).end,mismatch=Number.isFinite(state.x)&&Number.isFinite(state.y)&&Math.hypot(calculated.x-state.x,calculated.y-state.y)>ARM_CONFIG.telemetryMismatchMm;
    byId('elbowValue').textContent=`肘部 (${e.x.toFixed(1)}, ${e.y.toFixed(1)}) mm`;byId('telemetryWarning').textContent=mismatch?'角度计算位置与 STM32 坐标不一致':'';}}
function schedulePoll(){clearTimeout(pollTimer);if(!state.connected)return;const ms=document.hidden?ARM_CONFIG.polling.hiddenMs:
  state.controllerState==='MOVING'?ARM_CONFIG.polling.movingMs:ARM_CONFIG.polling.idleMs;
  pollTimer=setTimeout(()=>{session.send('STATUS',{dedupeKey:'status'});render();schedulePoll();},ms);}

async function disconnect(){clearTimeout(pollTimer);clearInterval(zeroTimer);await session.disconnect().catch(error=>log('ERR',error.message,'error'));
  view.clearPreview();setState(createControlState());}
async function connect(){if(!('serial' in navigator)){log('ERR','请使用支持 Web Serial 的桌面版 Chrome/Edge','error');return;}
  try{const authorized=await navigator.serial.getPorts(),port=authorized.length===1?authorized[0]:await navigator.serial.requestPort();
    await session.connect(port);setState({...createControlState(),connected:true});log('SYS','串口已连接');session.send('STATUS',{dedupeKey:'status'});}
  catch(error){if(error.name!=='NotFoundError')log('ERR',error.message,'error');}}
function send(command,options){if(session.send(command,options))log('TX',command);}

byId('connectButton').addEventListener('click',connect);byId('disconnectButton').addEventListener('click',disconnect);
for(const [id,command,options] of [['enableButton','ENABLE',{}],['disableButton','DISABLE',{priority:'disable'}],['stopButton','STOP',{priority:'stop'}],['statusButton','STATUS',{dedupeKey:'status'}]])
  byId(id).addEventListener('click',()=>send(command,options));
byId('commandForm').addEventListener('submit',(event)=>{event.preventDefault();const command=byId('commandInput').value.trim();
  if(command&&!/[\r\n]/.test(command)){send(command);byId('commandInput').value='';}});
byId('workspace').addEventListener('click',(event)=>{if(!derivePermissions(state).selectTarget)return;const target=view.eventToWorld(event);
  const result=solveTarget(target.x,target.y,{j1:state.j1,j2:state.j2});
  if(!result.reachable){view.clearPreview();byId('targetReason').textContent=result.reason;setState({...state,pendingTarget:null,targetValid:false});return;}
  const rounded={x:Number(target.x.toFixed(1)),y:Number(target.y.toFixed(1))};view.renderPreview(rounded,result.selected);
  byId('targetCoordinates').textContent=`X=${rounded.x.toFixed(1)} Y=${rounded.y.toFixed(1)} mm`;byId('targetReason').textContent='';
  byId('targetJoints').textContent=`预计 J1=${result.selected.j1.toFixed(1)}° J2=${result.selected.j2.toFixed(1)}°`;
  setState({...state,pendingTarget:rounded,targetValid:true});});
byId('cancelTargetButton').addEventListener('click',()=>{view.clearPreview();byId('targetCoordinates').textContent='未选择目标';byId('targetJoints').textContent='预计角度 --';setState({...state,pendingTarget:null,targetValid:false});});
byId('confirmTargetButton').addEventListener('click',()=>{if(!derivePermissions(state).confirmTarget)return;
  send(`GOTO ${state.pendingTarget.x.toFixed(1)} ${state.pendingTarget.y.toFixed(1)}`);});
byId('zeroPrepareButton').addEventListener('click',()=>{send('ZERO PREPARE');setState({...state,zeroConfirmUntil:Date.now()+10000});
  clearInterval(zeroTimer);zeroTimer=setInterval(()=>{const seconds=Math.max(0,Math.ceil((state.zeroConfirmUntil-Date.now())/1000));byId('zeroCountdown').textContent=seconds?`${seconds}s`:'已取消';
    if(!seconds){clearInterval(zeroTimer);setState({...state,zeroConfirmUntil:0});}},250);});
byId('zeroConfirmButton').addEventListener('click',()=>{if(derivePermissions(state).zeroConfirm)send('ZERO CONFIRM');clearInterval(zeroTimer);setState({...state,zeroConfirmUntil:0});});
byId('clearLogButton').addEventListener('click',()=>byId('serialLog').replaceChildren());

session.addEventListener('line',({detail})=>{log('RX',detail.line,detail.event.kind==='error'?'error':'normal');
  setState(reduceFirmwareEvent(state,detail.event));if(detail.event.kind==='reached'){view.clearPreview();send('STATUS',{dedupeKey:'status'});}});
session.addEventListener('error',({detail})=>{log('ERR',detail.message,'error');void disconnect();});
document.addEventListener('visibilitychange',schedulePoll);navigator.serial?.addEventListener('disconnect',()=>void disconnect());
window.addEventListener('beforeunload',()=>{void session.disconnect();});render();
```

零位确认窗口固定为 10 秒；串口断开、控制器离开 `READY`、出现 `FAULT` 或倒计时结束时，立即清除 `zeroConfirmUntil` 并禁用“确认标定”。

错误处理固定为三类：浏览器/权限错误写入日志但保持未连接；串口读写错误执行 `disconnect()`；固件 `ERR` 行只高亮原始错误码，不修改为成功状态，也不自动重发运动命令。

在 `web/styles.css` 追加：

```css
.log-error{color:#ff8f8f;font-weight:700}.log-normal{color:#d7e3ef}
#connectionBadge.stale{background:#8a5a00;color:#fff3cf;padding:4px 8px;border-radius:999px}
```

`render()` 根据 `isStatusFresh(state)` 切换 `connectionBadge` 的 `stale` 类和“状态过期”文字。`beforeunload` 只做尽力释放，安全联锁不能依赖其异步完成。

- [ ] **步骤 4：运行模块测试并提交**

```powershell
pwsh -NoProfile -File tools/run_web_tests.ps1
git add web/index.html web/styles.css web/app.mjs
git commit -m "feat: 添加机械臂网页控制台"
```

### 任务 8：实现 Windows 一键启动服务

**文件：**
- 创建：`tools/start_arm_ui.ps1`
- 创建：`start_ui.bat`
- 创建：`tests/web/start-ui-smoke.ps1`

- [ ] **步骤 1：编写本地服务器冒烟测试**

```powershell
# tests/web/start-ui-smoke.ps1
$ErrorActionPreference='Stop';$repoRoot=Split-Path -Parent (Split-Path -Parent $PSScriptRoot);$port=18765
$process=Start-Process powershell.exe -WindowStyle Hidden -PassThru -ArgumentList @('-NoProfile','-ExecutionPolicy','Bypass','-File',(Join-Path $repoRoot 'tools\start_arm_ui.ps1'),'-Port',$port,'-NoBrowser')
try{$response=$null;for($i=0;$i-lt 30-and $null-eq $response;$i++){Start-Sleep -Milliseconds 100;try{$response=Invoke-WebRequest "http://localhost:$port/" -UseBasicParsing}catch{}}
  if($null-eq $response){throw 'UI server did not start'};if($response.StatusCode-ne 200){throw "Unexpected status"};if($response.Content-notmatch '机械臂控制台'){throw 'index missing'}}
finally{if(-not $process.HasExited){Stop-Process -Id $process.Id -Force}}
```

- [ ] **步骤 2：运行冒烟测试验证失败**

运行：`pwsh -NoProfile -File tests/web/start-ui-smoke.ps1`

预期：FAIL，`tools/start_arm_ui.ps1` 不存在或服务器未启动。

- [ ] **步骤 3：实现安全静态服务器和双击入口**

```powershell
# tools/start_arm_ui.ps1
[CmdletBinding()]param([ValidateRange(1024,65535)][int]$Port=8765,[switch]$NoBrowser)
$ErrorActionPreference='Stop';$repoRoot=Split-Path -Parent $PSScriptRoot;$webRoot=[IO.Path]::GetFullPath((Join-Path $repoRoot 'web'));$webPrefix=$webRoot.TrimEnd('\')+'\';$prefix="http://localhost:$Port/"
$mime=@{'.html'='text/html; charset=utf-8';'.css'='text/css; charset=utf-8';'.js'='text/javascript; charset=utf-8';'.mjs'='text/javascript; charset=utf-8';'.svg'='image/svg+xml'}
$listener=[Net.HttpListener]::new();$listener.Prefixes.Add($prefix);try{$listener.Start()}catch{throw "Unable to start $prefix. Port may be in use. $($_.Exception.Message)"}
Write-Host "Arm UI: $prefix";Write-Host 'Close this window or press Ctrl+C to stop.';if(-not $NoBrowser){Start-Process $prefix}
try{while($listener.IsListening){$c=$listener.GetContext();$relative=[Uri]::UnescapeDataString($c.Request.Url.AbsolutePath.TrimStart('/'));if([string]::IsNullOrWhiteSpace($relative)){$relative='index.html'}
  $candidate=[IO.Path]::GetFullPath((Join-Path $webRoot $relative.Replace('/','\')));if(-not $candidate.StartsWith($webPrefix,[StringComparison]::OrdinalIgnoreCase)-or-not(Test-Path -LiteralPath $candidate -PathType Leaf)){$c.Response.StatusCode=404;$c.Response.Close();continue}
  $bytes=[IO.File]::ReadAllBytes($candidate);$ext=[IO.Path]::GetExtension($candidate).ToLowerInvariant();$c.Response.ContentType=if($mime.ContainsKey($ext)){$mime[$ext]}else{'application/octet-stream'}
  $c.Response.ContentLength64=$bytes.Length;$c.Response.OutputStream.Write($bytes,0,$bytes.Length);$c.Response.Close()}}
finally{$listener.Stop();$listener.Close()}
```

```bat
:: start_ui.bat
@echo off
cd /d "%~dp0"
start "Arm UI Server" /min powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0tools\start_arm_ui.ps1"
```

- [ ] **步骤 4：验证服务和路径穿越保护**

在冒烟测试中加入对 `http://localhost:$port/..%2FREADME.md` 的请求，预期 HTTP `404`，然后运行：

```powershell
pwsh -NoProfile -File tests/web/start-ui-smoke.ps1
```

预期：主页 `200`，路径穿越 `404`，退出码 `0`。

- [ ] **步骤 5：提交启动入口**

```powershell
git add tools/start_arm_ui.ps1 start_ui.bat tests/web/start-ui-smoke.ps1
git commit -m "feat: 添加 Windows 一键启动入口"
```

### 任务 9：补充 README 与操作说明

**文件：**
- 修改：`README.md`

- [ ] **步骤 1：添加 Web 串口控制台章节**

在构建和烧录说明之后加入：

```markdown
## Web 串口控制台

### 环境要求

- Windows 10/11；
- 桌面版 Google Chrome 或 Microsoft Edge；
- CH340 已连接 STM32 的 USART1；
- 串口未被 STM32CubeIDE、串口助手或其他程序占用。

### 一键启动

双击仓库根目录的 `start_ui.bat`。脚本会启动 `http://localhost:8765` 并打开浏览器。最小化的 `Arm UI Server` PowerShell 窗口是本地服务进程，关闭该窗口即可停止服务。

1. 点击“连接串口”；
2. 在浏览器弹窗中选择 CH340 对应端口，当前通常为 `COM11`；
3. 确认页面收到 `STATUS`，再点击“使能”；
4. 在工作区点击目标点，检查预览坐标和姿态；
5. 点击“确认前往”后才会发送 `GOTO X Y`；
6. 测试结束点击“失能”。

“零位标定”会把当前伸直姿态定义为机械零位，不是自动回到零位。只有确认机械臂已人工摆正、静止且周围安全时，才依次执行“准备标定”和“确认标定”。

网页中的 STOP 是软件急停，不能替代电机电源侧的物理断电装置。首次测试必须保持空载，并确保能够立即切断电机电源。
```

- [ ] **步骤 2：运行文档标记检查**

```powershell
$markers=@('start_ui.bat','连接串口','确认前往','零位标定','软件急停','COM11')
foreach($marker in $markers){if(-not(Select-String -Path README.md -Pattern ([regex]::Escape($marker)) -Quiet)){throw "README marker missing: $marker"}}
```

预期：无异常。

- [ ] **步骤 3：提交 README**

```powershell
git add README.md
git commit -m "docs: 添加网页控制台使用说明"
```

### 任务 10：浏览器与空载实机验收

**文件：**
- 修改：`docs/bringup-checklist.md`

- [ ] **步骤 1：运行全部自动化检查**

```powershell
pwsh -NoProfile -File tools/run_web_tests.ps1
pwsh -NoProfile -File tests/web/start-ui-smoke.ps1
pwsh -NoProfile -File tools/run_host_tests.ps1
pwsh -NoProfile -File tools/check_firmware_compile.ps1
git diff --check
```

预期：Web 测试、服务器冒烟测试、4 个固件主机测试和 ARM 对象编译检查全部通过，`git diff --check` 无输出。

- [ ] **步骤 2：在 Chrome 验证基本页面流程**

双击 `start_ui.bat`，逐项确认：

```text
[ ] 页面从 http://localhost:8765 打开
[ ] 未连接时除“连接串口”外的运动按钮禁用
[ ] 连接 CH340 后日志显示 TX STATUS 和 RX STATUS
[ ] READY 状态显示 J1/J2/X/Y、肘部坐标和实线姿态
[ ] 点击可达点只出现红色目标和半透明预览
[ ] 点击不可达点时“确认前往”禁用并显示原因
[ ] STOP 按钮在页面滚动后仍可见
[ ] 断开串口后运动按钮立即禁用
```

- [ ] **步骤 3：在 Edge 重复串口兼容性检查**

关闭 Chrome 页面和串口，使用 Edge 打开 `http://localhost:8765`，确认端口选择、连接、`STATUS` 和断开流程均正常。禁止两个浏览器同时打开同一串口。

- [ ] **步骤 4：执行小幅度空载运动**

机械臂未连接负载、周围无人员和易损物，电源侧可立即断电。按顺序执行：

```text
连接串口
STATUS
ENABLE
在当前末端附近选择一个小幅度可达点
确认前往
等待 OK REACHED
STATUS
DISABLE
```

验收：只发送一次 `GOTO`；运动中不能确认第二个目标；实时图形随 `J1/J2` 更新；到位后目标预览清除；最终状态与实际姿态一致。

- [ ] **步骤 5：验证 STOP、拔线和状态过期联锁**

```text
[ ] 运动中点击 STOP，下一条安全命令为 STOP，页面禁止新 GOTO
[ ] 拔出 CH340，页面停止轮询并进入未连接/异常状态
[ ] 暂停固件回复超过 1.5 秒，页面显示状态过期并禁止确认目标
[ ] 故障或 ERR 行保留在日志中，不被显示为成功
```

- [ ] **步骤 6：记录并提交验收结果**

在 `docs/bringup-checklist.md` 末尾增加“Web 串口控制台”章节，记录 Chrome、Edge、目标预览、`STOP`、拔线、实际测试日期、串口号和最终 `DISABLE` 状态。

```powershell
git add docs/bringup-checklist.md
git commit -m "test: 记录网页控制台实机验收"
```

## 最终完成检查

- [ ] `git status --short` 无未提交文件；
- [ ] `pwsh -NoProfile -File tools/run_web_tests.ps1` 通过；
- [ ] `pwsh -NoProfile -File tests/web/start-ui-smoke.ps1` 通过；
- [ ] `pwsh -NoProfile -File tools/run_host_tests.ps1` 通过；
- [ ] `pwsh -NoProfile -File tools/check_firmware_compile.ps1` 通过；
- [ ] Chrome 和 Edge 均完成串口连接与断开验证；
- [ ] 空载小幅度运动、`STOP`、状态过期和拔线联锁通过；
- [ ] 测试结束已发送 `DISABLE`；
- [ ] README 和 `docs/bringup-checklist.md` 与实际行为一致。
