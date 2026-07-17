import {
  connectionDisplay,
  formatGoto,
  getPollInterval,
  hasTelemetryMismatch,
} from './app-logic.mjs';
import { forwardKinematics, solveTarget } from './arm-kinematics.mjs';
import {
  createControlState,
  derivePermissions,
  reduceFirmwareEvent,
} from './control-state.mjs';
import { SerialSession } from './serial-session.mjs';
import { WorkspaceView } from './workspace-view.mjs';

const byId = (id) => document.getElementById(id);
const elements = {
  connectionBadge: byId('connectionBadge'),
  connectButton: byId('connectButton'),
  disconnectButton: byId('disconnectButton'),
  enableButton: byId('enableButton'),
  disableButton: byId('disableButton'),
  stopButton: byId('stopButton'),
  statusButton: byId('statusButton'),
  zeroPrepareButton: byId('zeroPrepareButton'),
  zeroConfirmButton: byId('zeroConfirmButton'),
  zeroCountdown: byId('zeroCountdown'),
  workspace: byId('workspace'),
  targetReason: byId('targetReason'),
  targetCoordinates: byId('targetCoordinates'),
  targetJoints: byId('targetJoints'),
  cancelTargetButton: byId('cancelTargetButton'),
  confirmTargetButton: byId('confirmTargetButton'),
  controllerState: byId('controllerState'),
  faultValue: byId('faultValue'),
  j1Value: byId('j1Value'),
  j2Value: byId('j2Value'),
  xValue: byId('xValue'),
  yValue: byId('yValue'),
  elbowValue: byId('elbowValue'),
  telemetryWarning: byId('telemetryWarning'),
  commandForm: byId('commandForm'),
  commandInput: byId('commandInput'),
  commandSendButton: byId('commandSendButton'),
  clearLogButton: byId('clearLogButton'),
  serialLog: byId('serialLog'),
};

let state = createControlState();
let pollTimer = null;
let zeroTimer = null;
let disconnecting = false;
const session = new SerialSession();
const workspaceView = new WorkspaceView(elements.workspace);

function metricText(element, text) {
  element.querySelector('strong').textContent = text;
}

function log(direction, text, kind = 'normal') {
  const line = document.createElement('div');
  line.className = `log-entry log-${kind}`;
  line.textContent = `${new Date().toLocaleTimeString()} ${direction} ${text}`;
  elements.serialLog.append(line);
  while (elements.serialLog.childElementCount > 500) {
    elements.serialLog.firstElementChild.remove();
  }
  elements.serialLog.scrollTop = elements.serialLog.scrollHeight;
}

function resetTargetDisplay() {
  workspaceView.clearPreview();
  elements.targetCoordinates.textContent = '未选择目标';
  elements.targetJoints.textContent = '预计角度 --';
  elements.targetReason.textContent = '';
}

function render() {
  const permissions = derivePermissions(state);
  const connection = connectionDisplay(state);

  elements.connectButton.disabled = !permissions.connect;
  elements.disconnectButton.disabled = !permissions.disconnect;
  elements.enableButton.disabled = !permissions.enable;
  elements.disableButton.disabled = !permissions.disable;
  elements.stopButton.disabled = !permissions.stop;
  elements.statusButton.disabled = !permissions.status;
  elements.zeroPrepareButton.disabled = !permissions.zeroPrepare;
  elements.zeroConfirmButton.disabled = !permissions.zeroConfirm;
  elements.confirmTargetButton.disabled = !permissions.confirmTarget;
  elements.cancelTargetButton.disabled = state.pendingTarget === null;
  elements.commandInput.disabled = !permissions.manualCommand;
  elements.commandSendButton.disabled = !permissions.manualCommand;
  elements.workspace.classList.toggle('locked', !permissions.selectTarget);

  elements.connectionBadge.textContent = connection.label;
  elements.connectionBadge.classList.toggle('connected', state.connected && !connection.stale);
  elements.connectionBadge.classList.toggle('stale', connection.stale);
  elements.controllerState.textContent = state.controllerState;
  elements.faultValue.textContent = `FAULT ${state.fault ?? '--'}`;
  metricText(elements.j1Value, Number.isFinite(state.j1) ? `${state.j1.toFixed(1)}°` : '--°');
  metricText(elements.j2Value, Number.isFinite(state.j2) ? `${state.j2.toFixed(1)}°` : '--°');
  metricText(elements.xValue, Number.isFinite(state.x) ? `${state.x.toFixed(1)} mm` : '-- mm');
  metricText(elements.yValue, Number.isFinite(state.y) ? `${state.y.toFixed(1)} mm` : '-- mm');

  if (Number.isFinite(state.j1) && Number.isFinite(state.j2)) {
    workspaceView.renderActual(state.j1, state.j2);
    const elbow = forwardKinematics(state.j1, state.j2).elbow;
    elements.elbowValue.textContent = `肘部 (${elbow.x.toFixed(1)}, ${elbow.y.toFixed(1)}) mm`;
  }
  else {
    elements.elbowValue.textContent = '肘部坐标 --';
  }

  elements.telemetryWarning.textContent = hasTelemetryMismatch(state)
    ? '角度计算位置与 STM32 返回坐标不一致'
    : '';
}

function schedulePoll() {
  clearTimeout(pollTimer);
  if (!state.connected) {
    return;
  }
  pollTimer = setTimeout(() => {
    sendCommand('STATUS', { dedupeKey: 'status' });
    render();
    schedulePoll();
  }, getPollInterval(state, document.hidden));
}

function setState(nextState) {
  state = nextState;
  render();
  schedulePoll();
}

function sendCommand(command, options) {
  const queued = session.send(command, options);
  if (queued) {
    log('TX >', command, 'tx');
  }
  return queued;
}

async function connect() {
  if (!('serial' in navigator)) {
    log('ERR', '请使用支持 Web Serial 的桌面版 Chrome 或 Edge', 'error');
    return;
  }

  try {
    const authorizedPorts = await navigator.serial.getPorts();
    const port = authorizedPorts.length === 1
      ? authorizedPorts[0]
      : await navigator.serial.requestPort();
    await session.connect(port);
    setState({ ...createControlState(), connected: true });
    log('SYS', '串口已连接', 'system');
    sendCommand('STATUS', { dedupeKey: 'status' });
  }
  catch (error) {
    if (error.name !== 'NotFoundError') {
      log('ERR', error.message, 'error');
    }
  }
}

async function disconnect() {
  if (disconnecting) {
    return;
  }
  disconnecting = true;
  clearTimeout(pollTimer);
  clearInterval(zeroTimer);
  try {
    await session.disconnect();
  }
  catch (error) {
    log('ERR', error.message, 'error');
  }
  finally {
    resetTargetDisplay();
    setState(createControlState());
    log('SYS', '串口已断开', 'system');
    disconnecting = false;
  }
}

function setCommandingState(controllerState, clearTarget) {
  if (clearTarget) {
    resetTargetDisplay();
  }
  setState({
    ...state,
    controllerState,
    pendingTarget: clearTarget ? null : state.pendingTarget,
    targetValid: false,
    zeroConfirmUntil: 0,
  });
}

function handleWorkspaceClick(event) {
  if (!derivePermissions(state).selectTarget) {
    elements.targetReason.textContent = '控制器未就绪或状态已过期';
    return;
  }

  const target = workspaceView.eventToWorld(event);
  const result = solveTarget(target.x, target.y, { j1: state.j1, j2: state.j2 });
  if (!result.reachable) {
    resetTargetDisplay();
    elements.targetReason.textContent = result.reason === 'UNREACHABLE'
      ? '目标超出最大工作半径'
      : '目标超过关节限位';
    setState({ ...state, pendingTarget: null, targetValid: false });
    return;
  }

  const roundedTarget = {
    x: Number(target.x.toFixed(1)),
    y: Number(target.y.toFixed(1)),
  };
  workspaceView.renderPreview(roundedTarget, result.selected);
  elements.targetCoordinates.textContent = `X=${roundedTarget.x.toFixed(1)} Y=${roundedTarget.y.toFixed(1)} mm`;
  elements.targetJoints.textContent = `预计 J1=${result.selected.j1.toFixed(1)}° J2=${result.selected.j2.toFixed(1)}°`;
  elements.targetReason.textContent = '等待确认，不会立即运动';
  setState({ ...state, pendingTarget: roundedTarget, targetValid: true });
}

function startZeroCountdown() {
  clearInterval(zeroTimer);
  zeroTimer = setInterval(() => {
    const remaining = Math.max(0, state.zeroConfirmUntil - Date.now());
    const seconds = Math.ceil(remaining / 1000);
    elements.zeroCountdown.textContent = seconds > 0 ? `${seconds} 秒内确认` : '确认窗口已取消';
    if (seconds === 0) {
      clearInterval(zeroTimer);
      setState({ ...state, zeroConfirmUntil: 0 });
    }
  }, 250);
}

function normalizeControllerState(nextState, event) {
  if (event.kind === 'ok') {
    if (event.message === 'READY') {
      return { ...nextState, controllerState: 'READY' };
    }
    if (event.message === 'DISABLED') {
      return { ...nextState, controllerState: 'DISABLED' };
    }
  }
  return nextState;
}

elements.connectButton.addEventListener('click', connect);
elements.disconnectButton.addEventListener('click', disconnect);
elements.enableButton.addEventListener('click', () => {
  if (sendCommand('ENABLE')) setCommandingState('ENABLING', false);
});
elements.disableButton.addEventListener('click', () => {
  if (sendCommand('DISABLE', { priority: 'disable' })) setCommandingState('DISABLING', true);
});
elements.stopButton.addEventListener('click', () => {
  if (sendCommand('STOP', { priority: 'stop' })) setCommandingState('STOPPING', true);
});
elements.statusButton.addEventListener('click', () => sendCommand('STATUS', { dedupeKey: 'status' }));
elements.workspace.addEventListener('click', handleWorkspaceClick);
elements.cancelTargetButton.addEventListener('click', () => {
  resetTargetDisplay();
  setState({ ...state, pendingTarget: null, targetValid: false });
});
elements.confirmTargetButton.addEventListener('click', () => {
  if (!derivePermissions(state).confirmTarget) return;
  if (sendCommand(formatGoto(state.pendingTarget))) setCommandingState('COMMANDING', false);
});
elements.zeroPrepareButton.addEventListener('click', () => {
  if (!sendCommand('ZERO PREPARE')) return;
  setState({ ...state, zeroConfirmUntil: Date.now() + 10000 });
  startZeroCountdown();
});
elements.zeroConfirmButton.addEventListener('click', () => {
  if (!derivePermissions(state).zeroConfirm) return;
  sendCommand('ZERO CONFIRM');
  clearInterval(zeroTimer);
  elements.zeroCountdown.textContent = '';
  setState({ ...state, zeroConfirmUntil: 0 });
});
elements.commandForm.addEventListener('submit', (event) => {
  event.preventDefault();
  const command = elements.commandInput.value.trim();
  if (!command || /[\r\n]/.test(command)) return;
  sendCommand(command);
  elements.commandInput.value = '';
});
elements.clearLogButton.addEventListener('click', () => elements.serialLog.replaceChildren());

session.addEventListener('line', ({ detail }) => {
  log('RX <', detail.line, detail.event.kind === 'error' ? 'error' : 'normal');
  let nextState = normalizeControllerState(
    reduceFirmwareEvent(state, detail.event),
    detail.event,
  );
  if (
    nextState.controllerState !== 'READY'
    || (Number.isFinite(nextState.fault) && nextState.fault !== 0)
  ) {
    clearInterval(zeroTimer);
    elements.zeroCountdown.textContent = '';
    nextState = { ...nextState, zeroConfirmUntil: 0 };
  }
  if (detail.event.kind === 'reached') {
    resetTargetDisplay();
    sendCommand('STATUS', { dedupeKey: 'status' });
  }
  if (detail.event.kind === 'error') {
    nextState = { ...nextState, zeroConfirmUntil: 0, targetValid: false };
  }
  if (detail.event.kind === 'ok' && detail.event.message === 'ZEROED') {
    sendCommand('STATUS', { dedupeKey: 'status' });
  }
  setState(nextState);
});

session.addEventListener('error', ({ detail }) => {
  log('ERR', detail.message, 'error');
  void disconnect();
});

document.addEventListener('visibilitychange', schedulePoll);
navigator.serial?.addEventListener('disconnect', () => void disconnect());
window.addEventListener('beforeunload', () => {
  void session.disconnect();
});

resetTargetDisplay();
render();
