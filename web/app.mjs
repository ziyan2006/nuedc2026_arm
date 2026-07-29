import {
  connectionDisplay,
  formatGoto,
  formatPidGet,
  formatPidSave,
  formatPidSet,
  formatLiftHeight,
  getPollInterval,
  hasTelemetryMismatch,
  normalizeWorkspaceTarget,
  placeTargetPopover,
} from './app-logic.mjs';
import { forwardKinematics, solveTarget } from './arm-kinematics.mjs';
import {
  createControlState,
  derivePermissions,
  reduceFirmwareEvent,
} from './control-state.mjs';
import { SerialSession } from './serial-session.mjs';
import { DebugBridge } from './debug-bridge.mjs';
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
  pidJointSelect: byId('pidJointSelect'),
  pidReadButton: byId('pidReadButton'),
  pidSpeedKpInput: byId('pidSpeedKpInput'),
  pidSpeedKiInput: byId('pidSpeedKiInput'),
  pidPositionKpInput: byId('pidPositionKpInput'),
  pidPositionKiInput: byId('pidPositionKiInput'),
  pidSpeedKpApplyButton: byId('pidSpeedKpApplyButton'),
  pidSpeedKiApplyButton: byId('pidSpeedKiApplyButton'),
  pidPositionKpApplyButton: byId('pidPositionKpApplyButton'),
  pidPositionKiApplyButton: byId('pidPositionKiApplyButton'),
  pidSaveButton: byId('pidSaveButton'),
  pidStatus: byId('pidStatus'),
  liftHeightInput: byId('liftHeightInput'),
  liftUpButton: byId('liftUpButton'),
  liftDownButton: byId('liftDownButton'),
  liftStatus: byId('liftStatus'),
  magnetOnButton: byId('magnetOnButton'),
  magnetOffButton: byId('magnetOffButton'),
  magnetStatus: byId('magnetStatus'),
  wristTargetInput: byId('wristTargetInput'),
  wristEnableButton: byId('wristEnableButton'),
  wristDisableButton: byId('wristDisableButton'),
  wristZeroButton: byId('wristZeroButton'),
  wristStopButton: byId('wristStopButton'),
  wristGotoButton: byId('wristGotoButton'),
  wristStatus: byId('wristStatus'),
  workspaceStage: byId('workspaceStage'),
  workspace: byId('workspace'),
  targetPopover: byId('targetPopover'),
  targetReason: byId('targetReason'),
  targetCoordinates: byId('targetCoordinates'),
  targetJoints: byId('targetJoints'),
  targetSnapNotice: byId('targetSnapNotice'),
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
  motionWarning: byId('motionWarning'),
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
let targetPopoverTarget = null;
let liftMotionActive = null;
let connectionKind = null;
const liftCommands = {
  UP: 'LIFT UP',
  DOWN: 'LIFT DOWN',
  STOP: 'LIFT STOP',
};
let session = new SerialSession();
const debugBridge = new DebugBridge();
const workspaceView = new WorkspaceView(elements.workspace);
const pidInputs = [
  elements.pidSpeedKpInput,
  elements.pidSpeedKiInput,
  elements.pidPositionKpInput,
  elements.pidPositionKiInput,
];
const pidApplyButtons = [
  elements.pidSpeedKpApplyButton,
  elements.pidSpeedKiApplyButton,
  elements.pidPositionKpApplyButton,
  elements.pidPositionKiApplyButton,
];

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
  targetPopoverTarget = null;
  elements.targetPopover.hidden = true;
  elements.targetCoordinates.textContent = '未选择目标';
  elements.targetJoints.textContent = '预计角度 --';
  elements.targetSnapNotice.textContent = '';
  elements.targetReason.textContent = '';
}

function positionTargetPopover() {
  if (elements.targetPopover.hidden || targetPopoverTarget === null) return;
  const stageBounds = elements.workspaceStage.getBoundingClientRect();
  const panelBounds = elements.targetPopover.getBoundingClientRect();
  const anchor = workspaceView.worldToElement(targetPopoverTarget);
  const position = placeTargetPopover(
    anchor,
    { width: panelBounds.width, height: panelBounds.height },
    { width: stageBounds.width, height: stageBounds.height },
  );
  elements.targetPopover.style.left = `${position.left}px`;
  elements.targetPopover.style.top = `${position.top}px`;
}

function showTargetPopover(target) {
  targetPopoverTarget = target;
  elements.targetPopover.hidden = false;
  positionTargetPopover();
}

function selectedPidJoint() {
  return elements.pidJointSelect.value;
}

function setPidStatus(text, error = false) {
  elements.pidStatus.textContent = text;
  elements.pidStatus.classList.toggle('error', error);
}

function showSelectedPidParameters() {
  const parameters = state.pid[selectedPidJoint()];
  const values = parameters
    ? [parameters.speedKp, parameters.speedKi, parameters.positionKp, parameters.positionKi]
    : ['', '', '', ''];
  pidInputs.forEach((input, index) => {
    input.value = values[index];
  });
  if (parameters) {
    setPidStatus(`设备参数已读取：速度 ${parameters.speedKp}/${parameters.speedKi}，位置 ${parameters.positionKp}/${parameters.positionKi}`);
  }
  else {
    setPidStatus('请先读取参数');
  }
}

function pidInputValue(input) {
  const value = input.valueAsNumber;
  return Number.isInteger(value) && value >= 0 && value <= 255 ? value : null;
}

function applyPidField(loop, term, input) {
  if (!derivePermissions(state).pidTune) return;
  const value = pidInputValue(input);
  if (value === null) {
    setPidStatus('参数必须是 0～255 的整数', true);
    input.focus();
    return;
  }
  if (sendCommand(formatPidSet(selectedPidJoint(), loop, term, value))) {
    setPidStatus('已发送临时参数，等待设备回读校验…');
  }
}

function liftStatusText() {
  const motion = liftMotionActive ?? state.lift.motion;
  const activity = motion === 'UP'
    ? '正在上升，松开后保持当前位置'
    : motion === 'DOWN'
      ? '正在下降，松开后保持当前位置'
      : state.lift.active
        ? '已保持当前位置'
        : 'PWM 未输出，按住按钮开始控制';
  const angle = Number.isFinite(state.lift.targetDeg)
    ? '目标 ' + state.lift.targetDeg.toFixed(1) + '°'
    : '目标角度未读取';
  const height = Number.isFinite(state.lift.heightMm)
    ? '目标高度 ' + state.lift.heightMm.toFixed(1) + ' mm（未标定）'
    : '高度未标定';
  return [activity, angle, height].join(' · ');
}

function magnetStatusText() {
  if (state.magnet.active === true) {
    return '已吸附：PB5 高电平输出';
  }
  if (state.magnet.active === false) {
    return '已释放：PB5 低电平输出';
  }
  return '未读取电磁铁状态';
}

function wristStatusText() {
  const angle = Number.isFinite(state.wrist.angleDeg)
    ? `当前 ${state.wrist.angleDeg.toFixed(1)}°`
    : '当前角度未读取';
  const target = Number.isFinite(state.wrist.targetDeg)
    ? `目标 ${state.wrist.targetDeg.toFixed(1)}°`
    : '目标角度未读取';
  const activity = state.wrist.state === 'ENABLED'
    ? '已使能'
    : state.wrist.state === 'DISABLED'
      ? '已失能'
      : '状态未读取';
  return [activity, angle, target].join(' · ');
}

function commitWristTarget() {
  const target = elements.wristTargetInput.valueAsNumber;
  if (!Number.isFinite(target) || target < -360 || target > 360) {
    elements.wristStatus.textContent = '目标角度必须是 -360～360° 的数字';
    elements.wristTargetInput.focus();
    return;
  }
  sendCommand(`WRIST GOTO ${target.toFixed(2)}`, { dedupeKey: 'wrist-goto' });
}

function startLiftMotion(direction) {
  if (!state.connected || liftMotionActive === direction) return;
  liftMotionActive = direction;
  render();
  sendCommand(liftCommands[direction], { dedupeKey: 'lift-motion' });
}

function stopLiftMotion() {
  if (!liftMotionActive) return;
  liftMotionActive = null;
  render();
  if (session.connected) {
    sendCommand(liftCommands.STOP, { dedupeKey: 'lift-stop' });
  }
}

function bindLiftHold(button, direction) {
  button.addEventListener('pointerdown', (event) => {
    if (button.disabled) return;
    event.preventDefault();
    button.setPointerCapture(event.pointerId);
    startLiftMotion(direction);
  });
  ['pointerup', 'pointercancel', 'pointerleave', 'lostpointercapture'].forEach((name) => {
    button.addEventListener(name, stopLiftMotion);
  });
}

function commitLiftHeight() {
  const command = formatLiftHeight(elements.liftHeightInput.valueAsNumber);
  if (command === null) {
    elements.liftStatus.textContent = '高度必须是 0～10000 mm 的数字';
    elements.liftHeightInput.focus();
    return;
  }
  if (sendCommand(command)) {
    setState({
      ...state,
      lift: {
        ...state.lift,
        heightMm: elements.liftHeightInput.valueAsNumber,
      },
    });
  }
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
  elements.pidJointSelect.disabled = !state.connected;
  elements.pidReadButton.disabled = !permissions.pidTune;
  elements.pidSaveButton.disabled = !permissions.pidTune;
  pidInputs.forEach((input) => { input.disabled = !permissions.pidTune; });
  pidApplyButtons.forEach((button) => { button.disabled = !permissions.pidTune; });
  elements.confirmTargetButton.disabled = !permissions.confirmTarget;
  elements.cancelTargetButton.disabled = state.pendingTarget === null;
  elements.commandInput.disabled = !permissions.manualCommand;
  elements.commandSendButton.disabled = !permissions.manualCommand;
  elements.liftHeightInput.disabled = !state.connected;
  elements.liftUpButton.disabled = !state.connected;
  elements.liftDownButton.disabled = !state.connected;
  elements.magnetOnButton.disabled = !state.connected;
  elements.magnetOffButton.disabled = !state.connected;
  elements.wristTargetInput.disabled = !state.connected;
  elements.wristEnableButton.disabled = !state.connected || state.wrist.state === 'ENABLED';
  elements.wristDisableButton.disabled = !state.connected || state.wrist.state === 'DISABLED';
  elements.wristZeroButton.disabled = !state.connected;
  elements.wristStopButton.disabled = !state.connected;
  elements.wristGotoButton.disabled = !state.connected || state.wrist.state !== 'ENABLED';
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
  elements.motionWarning.textContent = state.motionWarning === 'SETTLED_WITH_ERROR'
    ? '存在稳态误差，实线为实际位置'
    : '';
  elements.liftStatus.textContent = liftStatusText();
  elements.magnetStatus.textContent = magnetStatusText();
  elements.wristStatus.textContent = wristStatusText();
}

function schedulePoll() {
  clearTimeout(pollTimer);
  if (!state.connected) {
    return;
  }
  pollTimer = setTimeout(() => {
    sendCommand('STATUS', { dedupeKey: 'status' });
    sendCommand('WRIST STATUS', { dedupeKey: 'wrist-status' });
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
    bindSession(new SerialSession());
    connectionKind = '串口';
    const authorizedPorts = await navigator.serial.getPorts();
    const port = authorizedPorts.length === 1
      ? authorizedPorts[0]
      : await navigator.serial.requestPort();
    await session.connect(port);
    setState({ ...createControlState(), connected: true });
    void debugBridge.publishConnection(true, state);
    log('SYS', '串口已连接', 'system');
    sendCommand('STATUS', { dedupeKey: 'status' });
    sendCommand('LIFT STATUS', { dedupeKey: 'lift-status' });
    sendCommand('MAGNET STATUS', { dedupeKey: 'magnet-status' });
    sendCommand('WRIST STATUS', { dedupeKey: 'wrist-status' });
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
    stopLiftMotion();
    await session.whenIdle();
    await session.disconnect();
  }
  catch (error) {
    log('ERR', error.message, 'error');
  }
  finally {
    const disconnectedKind = connectionKind;
    resetTargetDisplay();
    setState(createControlState());
    void debugBridge.publishConnection(false, state);
    log('SYS', `${disconnectedKind ?? '设备'}已断开`, 'system');
    connectionKind = null;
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

  const rawTarget = workspaceView.eventToWorld(event);
  const normalizedTarget = normalizeWorkspaceTarget(rawTarget);
  if (!normalizedTarget.accepted) {
    resetTargetDisplay();
    elements.targetReason.textContent = normalizedTarget.reason === 'LOWER_HALF_PLANE'
      ? '目标必须位于第一、第二象限'
      : '目标超出最大工作半径';
    setState({ ...state, pendingTarget: null, targetValid: false });
    return;
  }
  const target = normalizedTarget.target;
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
  elements.targetSnapNotice.textContent = normalizedTarget.snapped
    ? '已吸附到最大伸直位置'
    : '';
  elements.targetReason.textContent = normalizedTarget.snapped
    ? '最大半径 245.38 mm，等待确认'
    : '等待确认，不会立即运动';
  setState({ ...state, pendingTarget: roundedTarget, targetValid: true });
  showTargetPopover(roundedTarget);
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
    if (event.message === 'ZERO_PENDING') {
      return { ...nextState, controllerState: 'ZERO_PENDING' };
    }
    if (event.message === 'ZEROED') {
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
bindLiftHold(elements.liftUpButton, 'UP');
bindLiftHold(elements.liftDownButton, 'DOWN');
elements.magnetOnButton.addEventListener('click', () => {
  sendCommand('MAGNET ON', { dedupeKey: 'magnet-command' });
});
elements.magnetOffButton.addEventListener('click', () => {
  sendCommand('MAGNET OFF', { dedupeKey: 'magnet-command' });
});
elements.wristEnableButton.addEventListener('click', () => {
  sendCommand('WRIST ENABLE', { dedupeKey: 'wrist-command' });
});
elements.wristDisableButton.addEventListener('click', () => {
  sendCommand('WRIST DISABLE', { dedupeKey: 'wrist-command' });
});
elements.wristZeroButton.addEventListener('click', () => {
  if (window.confirm('确认将腕部当前位置设置为零点？此操作不会让腕部自动转动。')) {
    sendCommand('WRIST ZERO', { dedupeKey: 'wrist-command' });
  }
});
elements.wristStopButton.addEventListener('click', () => {
  sendCommand('WRIST STOP', { priority: 'stop' });
});
elements.wristGotoButton.addEventListener('click', commitWristTarget);
elements.wristTargetInput.addEventListener('keydown', (event) => {
  if (event.key === 'Enter') {
    event.preventDefault();
    commitWristTarget();
  }
});
elements.liftHeightInput.addEventListener('change', commitLiftHeight);
elements.liftHeightInput.addEventListener('keydown', (event) => {
  if (event.key === 'Enter') {
    event.preventDefault();
    commitLiftHeight();
  }
});
elements.workspace.addEventListener('click', handleWorkspaceClick);
elements.cancelTargetButton.addEventListener('click', () => {
  resetTargetDisplay();
  setState({ ...state, pendingTarget: null, targetValid: false });
});
elements.confirmTargetButton.addEventListener('click', () => {
  if (!derivePermissions(state).confirmTarget) return;
  if (sendCommand(formatGoto(state.pendingTarget))) {
    elements.targetPopover.hidden = true;
    targetPopoverTarget = null;
    setCommandingState('COMMANDING', false);
  }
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
elements.pidJointSelect.addEventListener('change', showSelectedPidParameters);
elements.pidReadButton.addEventListener('click', () => {
  if (!derivePermissions(state).pidTune) return;
  if (sendCommand(formatPidGet(selectedPidJoint()))) {
    setPidStatus('正在读取设备参数…');
  }
});
elements.pidSpeedKpApplyButton.addEventListener('click', () => {
  applyPidField('SPEED', 'KP', elements.pidSpeedKpInput);
});
elements.pidSpeedKiApplyButton.addEventListener('click', () => {
  applyPidField('SPEED', 'KI', elements.pidSpeedKiInput);
});
elements.pidPositionKpApplyButton.addEventListener('click', () => {
  applyPidField('POSITION', 'KP', elements.pidPositionKpInput);
});
elements.pidPositionKiApplyButton.addEventListener('click', () => {
  applyPidField('POSITION', 'KI', elements.pidPositionKiInput);
});
elements.pidSaveButton.addEventListener('click', () => {
  if (!derivePermissions(state).pidTune) return;
  const jointName = selectedPidJoint() === 'SHOULDER' ? '肩部' : '肘部';
  if (!window.confirm(`确认把当前 ${jointName} PID 参数永久保存到电机？保存前请确认参数已经稳定运行。`)) {
    return;
  }
  if (sendCommand(formatPidSave(selectedPidJoint()))) {
    setPidStatus('正在保存到设备…');
  }
});
elements.commandForm.addEventListener('submit', (event) => {
  event.preventDefault();
  const command = elements.commandInput.value.trim();
  if (!command || /[\r\n]/.test(command)) return;
  sendCommand(command);
  elements.commandInput.value = '';
});
elements.clearLogButton.addEventListener('click', () => elements.serialLog.replaceChildren());

function onSessionLine({ detail }) {
  const logKind = detail.event.kind === 'error'
    ? 'error'
    : detail.event.kind === 'settled-with-error' ? 'warning' : 'normal';
  log('RX <', detail.line, logKind);
  let nextState = normalizeControllerState(
    reduceFirmwareEvent(state, detail.event),
    detail.event,
  );
  if (
    !['READY', 'ZERO_PENDING'].includes(nextState.controllerState)
    || (Number.isFinite(nextState.fault) && nextState.fault !== 0)
  ) {
    clearInterval(zeroTimer);
    elements.zeroCountdown.textContent = '';
    nextState = { ...nextState, zeroConfirmUntil: 0 };
  }
  if (['reached', 'settled-with-error'].includes(detail.event.kind)) {
    sendCommand('STATUS', { dedupeKey: 'status' });
  }
  if (detail.event.kind === 'error') {
    nextState = { ...nextState, zeroConfirmUntil: 0, targetValid: false };
  }
  if (detail.event.kind === 'ok' && detail.event.message === 'ZEROED') {
    sendCommand('STATUS', { dedupeKey: 'status' });
  }
  setState(nextState);
  void debugBridge.publishLine(detail, nextState);
  if (detail.event.kind === 'pid' && detail.event.joint === selectedPidJoint()) {
    showSelectedPidParameters();
  }
  else if (detail.event.kind === 'ok' && detail.event.message.startsWith('PID_APPLIED')) {
    setPidStatus('临时参数已应用，并通过设备回读校验');
  }
  else if (detail.event.kind === 'ok' && detail.event.message.startsWith('PID_SAVED')) {
    setPidStatus('参数已永久保存到电机');
  }
  else if (detail.event.kind === 'error' && detail.event.code.startsWith('PID_')) {
    setPidStatus(`调参失败：${detail.event.code}`, true);
  }
}

function onSessionError({ detail }) {
  log('ERR', detail.message, 'error');
  void debugBridge.publishError(detail, state);
  void disconnect();
}

function bindSession(nextSession) {
  session.removeEventListener('line', onSessionLine);
  session.removeEventListener('error', onSessionError);
  session = nextSession;
  session.addEventListener('line', onSessionLine);
  session.addEventListener('error', onSessionError);
}

document.addEventListener('visibilitychange', () => {
  if (document.hidden) {
    stopLiftMotion();
  }
  schedulePoll();
});
navigator.serial?.addEventListener('disconnect', () => {
  if (connectionKind === '串口') {
    void disconnect();
  }
});
window.addEventListener('beforeunload', () => {
  stopLiftMotion();
  debugBridge.stop();
  void session.disconnect();
});
window.addEventListener('resize', positionTargetPopover);

resetTargetDisplay();
bindSession(session);
render();
void debugBridge.start({
  sendCommand,
  getState: () => state,
  isSerialConnected: () => session.connected,
});
