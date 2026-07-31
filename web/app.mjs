import {
  connectionDisplay,
  formatGoto,
  formatLiftHeight,
  getPollInterval,
  hasTelemetryMismatch,
  normalizeWorkspaceTarget,
  placeTargetPopover,
  shouldDisplaySerialEvent,
} from './app-logic.mjs';
import { forwardKinematics, solveTarget } from './arm-kinematics.mjs';
import {
  createControlState,
  derivePermissions,
  reduceFirmwareEvent,
} from './control-state.mjs';
import { SerialSession } from './serial-session.mjs';
import { BluetoothSession } from './bluetooth-session.mjs';
import { DebugBridge } from './debug-bridge.mjs';
import { WorkspaceView } from './workspace-view.mjs';

const byId = (id) => document.getElementById(id);
const elements = {
  connectionBadge: byId('connectionBadge'),
  connectButton: byId('connectButton'),
  bluetoothConnectButton: byId('bluetoothConnectButton'),
  disconnectButton: byId('disconnectButton'),
  enableButton: byId('enableButton'),
  disableButton: byId('disableButton'),
  stopButton: byId('stopButton'),
  statusButton: byId('statusButton'),
  zeroPrepareButton: byId('zeroPrepareButton'),
  zeroConfirmButton: byId('zeroConfirmButton'),
  zeroCountdown: byId('zeroCountdown'),
  shoulderMotorOnline: byId('shoulderMotorOnline'),
  shoulderMotorAngle: byId('shoulderMotorAngle'),
  shoulderMotorError: byId('shoulderMotorError'),
  elbowMotorOnline: byId('elbowMotorOnline'),
  elbowMotorAngle: byId('elbowMotorAngle'),
  elbowMotorError: byId('elbowMotorError'),
  shoulderPidReadButton: byId('shoulderPidReadButton'),
  shoulderPidApplyButton: byId('shoulderPidApplyButton'),
  shoulderPidSaveButton: byId('shoulderPidSaveButton'),
  shoulderAngleKpInput: byId('shoulderAngleKpInput'),
  shoulderAngleKiInput: byId('shoulderAngleKiInput'),
  shoulderSpeedKpInput: byId('shoulderSpeedKpInput'),
  shoulderSpeedKiInput: byId('shoulderSpeedKiInput'),
  shoulderIqKpInput: byId('shoulderIqKpInput'),
  shoulderIqKiInput: byId('shoulderIqKiInput'),
  elbowPidReadButton: byId('elbowPidReadButton'),
  elbowPositionKpInput: byId('elbowPositionKpInput'),
  elbowPositionKiInput: byId('elbowPositionKiInput'),
  elbowPositionKdInput: byId('elbowPositionKdInput'),
  elbowSpeedKpInput: byId('elbowSpeedKpInput'),
  elbowSpeedKiInput: byId('elbowSpeedKiInput'),
  elbowSpeedKdInput: byId('elbowSpeedKdInput'),
  elbowCurrentKpInput: byId('elbowCurrentKpInput'),
  elbowCurrentKiInput: byId('elbowCurrentKiInput'),
  elbowCurrentKdInput: byId('elbowCurrentKdInput'),
  elbowPositionApplyButton: byId('elbowPositionApplyButton'),
  elbowSpeedApplyButton: byId('elbowSpeedApplyButton'),
  elbowCurrentApplyButton: byId('elbowCurrentApplyButton'),
  elbowPidSaveButton: byId('elbowPidSaveButton'),
  gravityK1Input: byId('gravityK1Input'),
  gravityK2Input: byId('gravityK2Input'),
  gravityMaxInput: byId('gravityMaxInput'),
  gravityRampInput: byId('gravityRampInput'),
  gravitySignInput: byId('gravitySignInput'),
  gravityApplyButton: byId('gravityApplyButton'),
  gravityEnableButton: byId('gravityEnableButton'),
  gravityDisableButton: byId('gravityDisableButton'),
  gravityStatus: byId('gravityStatus'),
  paperStartButton: byId('paperStartButton'),
  paperCaptureButton: byId('paperCaptureButton'),
  paperSaveButton: byId('paperSaveButton'),
  paperClearButton: byId('paperClearButton'),
  paperCornerLabel: byId('paperCornerLabel'),
  paperStatus: byId('paperStatus'),
  paperMetrics: byId('paperMetrics'),
  paperCorners: byId('paperCorners'),
  paperVerifyPoint: byId('paperVerifyPoint'),
  paperVerifyButton: byId('paperVerifyButton'),
  liftReferenceTopButton: byId('liftReferenceTopButton'),
  liftMoveTopButton: byId('liftMoveTopButton'),
  liftMoveBottomButton: byId('liftMoveBottomButton'),
  liftStatus: byId('liftStatus'),
  magnetOnButton: byId('magnetOnButton'),
  magnetOffButton: byId('magnetOffButton'),
  magnetStatus: byId('magnetStatus'),
  wristAngleInput: byId('wristAngleInput'),
  wristSetAngleButton: byId('wristSetAngleButton'),
  wristCenterButton: byId('wristCenterButton'),
  wristStatus: byId('wristStatus'),
  wristPulse: byId('wristPulse'),
  wristHolding: byId('wristHolding'),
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
const wristPresetButtons = [...document.querySelectorAll('.wrist-preset')];

let state = createControlState();
let pollTimer = null;
let renderFrame = null;
let zeroTimer = null;
let disconnecting = false;
let targetPopoverTarget = null;
let liftMotionActive = null;
let connectionKind = null;
let paperCalibrationActive = false;
let paperCaptureIndex = 0;
const paperCornerOrder = ['LB', 'RB', 'RT', 'LT'];
const paperCornerLabels = {
  LB: 'LB（左下）',
  RB: 'RB（右下）',
  RT: 'RT（右上）',
  LT: 'LT（左上）',
};
const liftCommands = {
  REFERENCE_TOP: 'LIFT REFERENCE TOP',
  GO_TOP: 'LIFT GO TOP',
  GO_BOTTOM: 'LIFT GO BOTTOM',
  STOP: 'LIFT STOP',
};
let session = new SerialSession();
const debugBridge = new DebugBridge();
const workspaceView = new WorkspaceView(elements.workspace);

function metricText(element, text) {
  element.querySelector('strong').textContent = text;
}

function log(direction, text, kind = 'normal') {
  const line = document.createElement('div');
  line.className = `log-entry log-${kind}`;
  line.textContent = `${new Date().toLocaleTimeString()} ${direction} ${text}`;
  elements.serialLog.append(line);
  while (elements.serialLog.childElementCount > 200) {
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

function liftStatusText() {
  const motion = liftMotionActive ?? state.lift.motion;
  const activity = motion === 'UP'
    ? '正在升向最高点'
    : motion === 'DOWN'
      ? '正在降向最低点'
      : state.lift.active
        ? '驱动已使能'
        : '驱动已失能';
  const reference = state.lift.reference === 'TOP' ? '最高点参考已确认' : '未确认最高点参考';
  const endpoint = state.lift.endpoint === 'TOP'
    ? '当前在最高点'
    : state.lift.endpoint === 'BOTTOM'
      ? '当前在安全最低点（预留 17 mm）'
      : '端点未知或正在运行';
  const position = Number.isFinite(state.lift.positionSteps)
    ? '位置 ' + state.lift.positionSteps + ' 脉冲'
    : '位置未知';
  const target = Number.isFinite(state.lift.targetSteps)
    ? '目标 ' + state.lift.targetSteps + ' 脉冲'
    : '目标未知';
  const rate = Number.isFinite(state.lift.rateHz) && state.lift.rateHz > 0
    ? '速度 ' + state.lift.rateHz + ' Hz'
    : '速度 0 Hz';
  const limits = [
    state.lift.lowerLimitActive ? '下限触发' : null,
    state.lift.upperLimitActive ? '上限触发' : null,
  ].filter(Boolean).join('、') || '限位正常';
  return [activity, reference, endpoint, position, target, rate, limits].join(' · ');
}

function scheduleRender() {
  if (renderFrame !== null) return;
  renderFrame = requestAnimationFrame(() => {
    renderFrame = null;
    render();
  });
}

function calibrationStatusText() {
  if (state.calibration === 'SAVED') {
    return '标定状态：已保存，上电自动恢复';
  }
  if (state.calibration === 'TEMPORARY') {
    return '标定状态：临时有效，尚未保存';
  }
  return '标定状态：未标定，需要临时标定';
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

function sendWristAngle(value) {
  const angle = Number(value);
  if (!Number.isFinite(angle) || angle < 0 || angle > 270) {
    return false;
  }
  elements.wristAngleInput.value = angle.toFixed(1);
  return sendCommand(`WRIST ANGLE ${angle.toFixed(1)}`, {
    dedupeKey: 'wrist-angle',
  });
}

function renderMotorStatus(motor, onlineElement, angleElement, errorElement, stale) {
  const online = state.connected && !stale && motor.online;
  const hasError = online && Number.isFinite(motor.error) && motor.error !== 0;
  onlineElement.textContent = online ? '在线' : '离线';
  onlineElement.classList.toggle('connected', online && !hasError);
  onlineElement.classList.toggle('error', hasError);
  angleElement.textContent = Number.isFinite(motor.angle) ? `${motor.angle.toFixed(1)}°` : '--°';
  errorElement.textContent = Number.isFinite(motor.error) ? String(motor.error) : '--';
}

const shoulderPidInputs = [
  ['angleKp', 'shoulderAngleKpInput'],
  ['angleKi', 'shoulderAngleKiInput'],
  ['speedKp', 'shoulderSpeedKpInput'],
  ['speedKi', 'shoulderSpeedKiInput'],
  ['iqKp', 'shoulderIqKpInput'],
  ['iqKi', 'shoulderIqKiInput'],
];

const elbowPidInputs = {
  POSITION: ['elbowPositionKpInput', 'elbowPositionKiInput', 'elbowPositionKdInput'],
  SPEED: ['elbowSpeedKpInput', 'elbowSpeedKiInput', 'elbowSpeedKdInput'],
  CURRENT: ['elbowCurrentKpInput', 'elbowCurrentKiInput', 'elbowCurrentKdInput'],
};

const gravityInputs = [
  ['link1GainDeg', 'gravityK1Input'],
  ['link2GainDeg', 'gravityK2Input'],
  ['maxBiasDeg', 'gravityMaxInput'],
  ['rampDegPerS', 'gravityRampInput'],
];

function updateTuningInput(element, value, fractionDigits = 0) {
  if (!Number.isFinite(value) || document.activeElement === element) return;
  element.value = fractionDigits > 0 ? value.toFixed(fractionDigits) : String(value);
}

function readUnsignedPidValues() {
  const values = shoulderPidInputs.map(([, key]) => Number(elements[key].value));
  return values.every((value) => Number.isInteger(value) && value >= 0 && value <= 255)
    ? values
    : null;
}

function readElbowPidValues(loop) {
  const values = elbowPidInputs[loop].map((key) => Number(elements[key].value));
  return values.every((value) => Number.isInteger(value) && value >= 0 && value <= 2000)
    ? values
    : null;
}

function applyElbowPid(loop) {
  const values = readElbowPidValues(loop);
  if (!values) {
    log('ERR', 'PID 参数必须是 0～2000 的整数', 'error');
    return;
  }
  if (loop === 'CURRENT'
    && !window.confirm('确认写入肘部电机电流环 PID？高增益可能导致剧烈振动、过流和发热。')) {
    return;
  }
  sendCommand(`MOTOR TUNE ELBOW ${loop} ${values.join(' ')}`, {
    dedupeKey: `elbow-pid-${loop.toLowerCase()}`,
  });
}

function readGravityValues() {
  const k1 = Number(elements.gravityK1Input.value);
  const k2 = Number(elements.gravityK2Input.value);
  const maximum = Number(elements.gravityMaxInput.value);
  const ramp = Number(elements.gravityRampInput.value);
  const sign = Number(elements.gravitySignInput.value);
  if (![k1, k2, maximum, ramp, sign].every(Number.isFinite)
    || Math.abs(k1) > 12 || Math.abs(k2) > 12 || maximum < 0 || maximum > 8
    || ramp <= 0 || ramp > 20 || ![-1, 1].includes(sign)) {
    return null;
  }
  return { k1, k2, maximum, ramp, sign };
}

function gravityStatusText() {
  const gravity = state.gravity;
  const stateText = gravity.enabled ? '已启用' : '已关闭';
  return `重力补偿：${stateText} · 当前偏置 ${gravity.biasDeg.toFixed(1)}° · K1 ${gravity.link1GainDeg.toFixed(1)}° · K2 ${gravity.link2GainDeg.toFixed(1)}°`;
}

function startLiftMotion(command) {
  if (!state.connected || liftMotionActive !== null) return;
  liftMotionActive = command;
  render();
  sendCommand(command, { dedupeKey: 'lift-motion' });
}

function stopLiftMotion() {
  if (!liftMotionActive) return;
  liftMotionActive = null;
  render();
  if (session.connected) {
    sendCommand(liftCommands.STOP, { dedupeKey: 'lift-stop' });
  }
}

function paperCornerCount(mask) {
  return paperCornerOrder.reduce(
    (count, _name, index) => count + ((mask & (1 << index)) !== 0 ? 1 : 0),
    0,
  );
}

function paperCornersText() {
  const values = paperCornerOrder.map((name) => {
    const point = state.paper.corners[name];
    return Number.isFinite(point?.x) && Number.isFinite(point?.y)
      ? `${name}(${point.x.toFixed(1)}, ${point.y.toFixed(1)})`
      : `${name}(--)`;
  });
  return `四角机械臂坐标：${values.join(' · ')}`;
}

function renderPaperCalibration() {
  const disabled = state.controllerState === 'DISABLED';
  const jointCalibrated = ['TEMPORARY', 'SAVED'].includes(state.calibration);
  const capturedCount = paperCornerCount(state.paper.mask);
  if (!paperCalibrationActive && state.paper.state === 'STAGED') {
    paperCalibrationActive = capturedCount < paperCornerOrder.length;
    paperCaptureIndex = capturedCount;
  }
  if (state.paper.state === 'SAVED') {
    paperCalibrationActive = false;
    paperCaptureIndex = paperCornerOrder.length;
  }
  const nextCorner = paperCornerOrder[Math.min(paperCaptureIndex, 3)];
  elements.paperStartButton.disabled = !(state.connected && disabled && jointCalibrated);
  elements.paperCaptureButton.disabled = !(
    state.connected && disabled && jointCalibrated
    && paperCalibrationActive && paperCaptureIndex < paperCornerOrder.length
  );
  elements.paperSaveButton.disabled = !(
    state.connected && state.paper.state === 'STAGED'
    && state.paper.mask === 15 && Number.isFinite(state.paper.rms)
  );
  elements.paperClearButton.disabled = !state.connected;
  elements.paperVerifyPoint.disabled = !(state.connected && state.paper.state === 'SAVED');
  elements.paperVerifyButton.disabled = !(
    state.connected && state.paper.state === 'SAVED'
    && state.controllerState === 'READY'
  );
  elements.paperCornerLabel.textContent = paperCaptureIndex >= paperCornerOrder.length
    ? '四角已记录，请检查拟合结果并保存'
    : `下一点：${paperCornerLabels[nextCorner]}`;
  elements.paperCaptureButton.textContent = paperCaptureIndex >= paperCornerOrder.length
    ? '四角记录完成'
    : `记录 ${nextCorner}`;
  elements.paperStatus.dataset.state = state.paper.state;
  elements.paperStatus.textContent = `纸面标定：${state.paper.state}`;
  elements.paperMetrics.textContent = Number.isFinite(state.paper.scale)
    ? `比例 ${state.paper.scale.toFixed(3)} · 旋转 ${state.paper.rotation.toFixed(1)}° · RMS ${state.paper.rms.toFixed(1)} mm · 最大 ${state.paper.maxError.toFixed(1)} mm`
    : '比例 -- · 旋转 -- · RMS -- · 最大误差 --';
  elements.paperCorners.textContent = paperCornersText();
  if (state.paper.mask === 15) {
    workspaceView.renderPaperOutline(state.paper.corners);
  }
  else {
    workspaceView.clearPaperOutline();
  }
}

function render() {
  const permissions = derivePermissions(state);
  const connection = connectionDisplay(state);
  const tuningAllowed = state.connected && !connection.stale
    && state.controllerState === 'DISABLED' && state.fault === 0;

  elements.connectButton.disabled = !permissions.connect;
  elements.bluetoothConnectButton.disabled = !permissions.connect;
  elements.disconnectButton.disabled = !permissions.disconnect;
  elements.enableButton.disabled = !permissions.enable;
  elements.disableButton.disabled = !permissions.disable;
  elements.stopButton.disabled = !permissions.stop;
  elements.statusButton.disabled = !permissions.status;
  elements.zeroPrepareButton.disabled = !permissions.zeroPrepare;
  elements.zeroConfirmButton.disabled = !permissions.zeroConfirm;
  elements.zeroCountdown.textContent = calibrationStatusText();
  elements.confirmTargetButton.disabled = !permissions.confirmTarget;
  elements.cancelTargetButton.disabled = state.pendingTarget === null;
  elements.commandInput.disabled = !permissions.manualCommand;
  elements.commandSendButton.disabled = !permissions.manualCommand;
  const referenceValid = state.lift.reference === 'TOP';
  const liftActive = liftMotionActive !== null || state.lift.active;
  elements.liftReferenceTopButton.disabled = !state.connected || liftActive || referenceValid;
  elements.liftMoveTopButton.disabled = !state.connected || !referenceValid || liftActive
    || state.lift.endpoint !== 'BOTTOM';
  elements.liftMoveBottomButton.disabled = !state.connected || !referenceValid || liftActive
    || state.lift.endpoint !== 'TOP';
  elements.magnetOnButton.disabled = !state.connected;
  elements.magnetOffButton.disabled = !state.connected;
  elements.wristAngleInput.disabled = !state.connected;
  elements.wristSetAngleButton.disabled = !state.connected;
  elements.wristCenterButton.disabled = !state.connected;
  wristPresetButtons.forEach((button) => {
    button.disabled = !state.connected;
  });
  elements.shoulderPidReadButton.disabled = !tuningAllowed;
  elements.shoulderPidApplyButton.disabled = !tuningAllowed;
  elements.shoulderPidSaveButton.disabled = !tuningAllowed;
  elements.elbowPidReadButton.disabled = !tuningAllowed;
  elements.elbowPositionApplyButton.disabled = !tuningAllowed;
  elements.elbowSpeedApplyButton.disabled = !tuningAllowed;
  elements.elbowCurrentApplyButton.disabled = !tuningAllowed;
  elements.elbowPidSaveButton.disabled = !tuningAllowed;
  elements.gravityApplyButton.disabled = !tuningAllowed;
  elements.gravityEnableButton.disabled = !tuningAllowed || state.gravity.enabled;
  elements.gravityDisableButton.disabled = !tuningAllowed || !state.gravity.enabled;
  shoulderPidInputs.forEach(([, key]) => {
    elements[key].disabled = !tuningAllowed;
  });
  Object.values(elbowPidInputs).flat().forEach((key) => {
    elements[key].disabled = !tuningAllowed;
  });
  gravityInputs.forEach(([, key]) => {
    elements[key].disabled = !tuningAllowed;
  });
  elements.gravitySignInput.disabled = !tuningAllowed;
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
  elements.wristStatus.textContent = Number.isFinite(state.wrist.angle)
    ? `已设置 ${state.wrist.angle.toFixed(1)}°`
    : '未读取腕部状态';
  elements.wristPulse.textContent = Number.isFinite(state.wrist.pulseUs)
    ? `${state.wrist.pulseUs} μs`
    : '-- μs';
  elements.wristHolding.textContent = state.wrist.holding ? '保持中' : '--';
  renderMotorStatus(
    state.motors.shoulder,
    elements.shoulderMotorOnline,
    elements.shoulderMotorAngle,
    elements.shoulderMotorError,
    connection.stale,
  );
  renderMotorStatus(
    state.motors.elbow,
    elements.elbowMotorOnline,
    elements.elbowMotorAngle,
    elements.elbowMotorError,
    connection.stale,
  );
  shoulderPidInputs.forEach(([property, key]) => {
    updateTuningInput(elements[key], state.pid.shoulder[property]);
  });
  Object.entries(elbowPidInputs).forEach(([loop, keys]) => {
    const values = state.pid.elbow[loop.toLowerCase()];
    updateTuningInput(elements[keys[0]], values.kp);
    updateTuningInput(elements[keys[1]], values.ki);
    updateTuningInput(elements[keys[2]], values.kd);
  });
  gravityInputs.forEach(([property, key]) => {
    updateTuningInput(elements[key], state.gravity[property], 1);
  });
  if (document.activeElement !== elements.gravitySignInput) {
    elements.gravitySignInput.value = String(state.gravity.sign);
  }
  elements.gravityStatus.textContent = state.connected
    ? gravityStatusText()
    : '未读取重力补偿状态';
  renderPaperCalibration();
}

function schedulePoll() {
  clearTimeout(pollTimer);
  if (!state.connected) {
    return;
  }
  pollTimer = setTimeout(() => {
    sendCommand('STATUS', { dedupeKey: 'status', quiet: true });
    sendCommand('LIFT STATUS', { dedupeKey: 'lift-status', quiet: true });
    schedulePoll();
  }, getPollInterval(state, document.hidden));
}

function setState(nextState) {
  state = nextState;
  scheduleRender();
  schedulePoll();
}

function sendCommand(command, options = {}) {
  const queued = session.send(command, options);
  if (queued && !options.quiet) {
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
    sendCommand('MOTOR DIAG SHOULDER PID', { dedupeKey: 'shoulder-pid', quiet: true });
    sendCommand('PAPER CALIBRATION STATUS', { dedupeKey: 'paper-status', quiet: true });
  }
  catch (error) {
    if (error.name !== 'NotFoundError') {
      log('ERR', error.message, 'error');
    }
  }
}

async function connectBluetooth() {
  if (!navigator.bluetooth) {
    log('ERR', '请使用支持 Web Bluetooth 的桌面版 Chrome 或 Edge', 'error');
    return;
  }

  try {
    bindSession(new BluetoothSession({ bluetooth: navigator.bluetooth }));
    connectionKind = '蓝牙 BT24';
    await session.connect();
    setState({ ...createControlState(), connected: true });
    void debugBridge.publishConnection(true, state);
    log('SYS', '蓝牙 BT24 已连接', 'system');
    sendCommand('STATUS', { dedupeKey: 'status' });
    sendCommand('LIFT STATUS', { dedupeKey: 'lift-status' });
    sendCommand('MAGNET STATUS', { dedupeKey: 'magnet-status' });
    sendCommand('WRIST STATUS', { dedupeKey: 'wrist-status' });
    sendCommand('MOTOR DIAG SHOULDER PID', { dedupeKey: 'shoulder-pid', quiet: true });
    sendCommand('PAPER CALIBRATION STATUS', { dedupeKey: 'paper-status', quiet: true });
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
    if (event.message === 'ZEROED' || event.message === 'CALIBRATION_TEMPORARY'
      || event.message === 'CALIBRATION_SAVED') {
      return { ...nextState, controllerState: 'DISABLED' };
    }
  }
  return nextState;
}

elements.connectButton.addEventListener('click', connect);
elements.bluetoothConnectButton.addEventListener('click', connectBluetooth);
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
elements.shoulderPidReadButton.addEventListener('click', () => {
  sendCommand('MOTOR DIAG SHOULDER PID', { dedupeKey: 'shoulder-pid' });
});
elements.shoulderPidApplyButton.addEventListener('click', () => {
  const values = readUnsignedPidValues();
  if (!values) {
    log('ERR', 'PID 参数必须是 0～255 的整数', 'error');
    return;
  }
  sendCommand(`MOTOR TUNE SHOULDER ${values.join(' ')}`, { dedupeKey: 'shoulder-pid-apply' });
});
elements.shoulderPidSaveButton.addEventListener('click', () => {
  const values = readUnsignedPidValues();
  if (!values) {
    log('ERR', 'PID 参数必须是 0～255 的整数', 'error');
    return;
  }
  if (!window.confirm('确认将 PID 保存到肩部电机 ROM？这会在电机断电后仍保留。')) return;
  sendCommand(`MOTOR TUNE SAVE SHOULDER ${values.join(' ')} CONFIRM`, {
    dedupeKey: 'shoulder-pid-save',
  });
});
elements.elbowPidReadButton.addEventListener('click', () => {
  sendCommand('MOTOR DIAG ELBOW PID', { dedupeKey: 'elbow-pid-read' });
});
elements.elbowPositionApplyButton.addEventListener('click', () => applyElbowPid('POSITION'));
elements.elbowSpeedApplyButton.addEventListener('click', () => applyElbowPid('SPEED'));
elements.elbowCurrentApplyButton.addEventListener('click', () => applyElbowPid('CURRENT'));
elements.elbowPidSaveButton.addEventListener('click', () => {
  if (!window.confirm('确认将肘部电机当前三个环路 PID 保存到 ROM？断电后仍会保留。')) return;
  sendCommand('MOTOR TUNE SAVE ELBOW CONFIRM', { dedupeKey: 'elbow-pid-save' });
});
elements.gravityApplyButton.addEventListener('click', () => {
  const values = readGravityValues();
  if (!values) {
    log('ERR', '重力补偿参数超出允许范围', 'error');
    return;
  }
  sendCommand(
    `GRAVITY SET ${values.k1.toFixed(1)} ${values.k2.toFixed(1)} ${values.maximum.toFixed(1)} ${values.ramp.toFixed(1)} ${values.sign}`,
    { dedupeKey: 'gravity-set' },
  );
});
elements.gravityEnableButton.addEventListener('click', () => {
  sendCommand('GRAVITY ON', { dedupeKey: 'gravity-enable' });
});
elements.gravityDisableButton.addEventListener('click', () => {
  sendCommand('GRAVITY OFF', { dedupeKey: 'gravity-disable' });
});
elements.paperStartButton.addEventListener('click', () => {
  if (!window.confirm('确认机械臂已失能，且末端可以安全手动拖动？')) return;
  paperCalibrationActive = true;
  paperCaptureIndex = 0;
  setState({
    ...state,
    paper: {
      ...state.paper,
      state: 'NONE',
      mask: 0,
      scale: null,
      rotation: null,
      rms: null,
      maxError: null,
      corners: { LB: null, RB: null, RT: null, LT: null },
    },
  });
  sendCommand('PAPER CALIBRATION START', { dedupeKey: 'paper-calibration' });
});

elements.paperCaptureButton.addEventListener('click', () => {
  const corner = paperCornerOrder[paperCaptureIndex];
  if (!corner) return;
  if (sendCommand(`PAPER CAPTURE ${corner}`, { dedupeKey: 'paper-capture' })) {
    paperCaptureIndex += 1;
    render();
  }
});

elements.paperSaveButton.addEventListener('click', () => {
  if (!window.confirm('确认四角和拟合误差正确，并保存到 STM32 Flash？')) return;
  sendCommand('PAPER CALIBRATION SAVE', { dedupeKey: 'paper-calibration' });
  sendCommand('PAPER CALIBRATION STATUS', { dedupeKey: 'paper-status', quiet: true });
});

elements.paperClearButton.addEventListener('click', () => {
  if (!window.confirm('确认清除已保存的 A4 纸坐标标定？')) return;
  paperCalibrationActive = false;
  paperCaptureIndex = 0;
  sendCommand('PAPER CALIBRATION CLEAR', { dedupeKey: 'paper-calibration' });
  sendCommand('PAPER CALIBRATION STATUS', { dedupeKey: 'paper-status', quiet: true });
});

elements.paperVerifyButton.addEventListener('click', () => {
  const [x, y] = elements.paperVerifyPoint.value.split(',').map(Number);
  if (!Number.isFinite(x) || !Number.isFinite(y)) return;
  if (!window.confirm(`确认升降机构位于顶部、电磁铁已关闭，并前往纸面坐标 (${x}, ${y})？`)) return;
  sendCommand(`PAPER GOTO ${x.toFixed(1)} ${y.toFixed(1)}`, { dedupeKey: 'paper-goto' });
});
elements.liftReferenceTopButton.addEventListener('click', () => {
  if (sendCommand(liftCommands.REFERENCE_TOP, { dedupeKey: 'lift-reference' })) {
    sendCommand('LIFT STATUS', { dedupeKey: 'lift-status' });
  }
});
elements.liftMoveTopButton.addEventListener('click', () => startLiftMotion(liftCommands.GO_TOP));
elements.liftMoveBottomButton.addEventListener('click', () => startLiftMotion(liftCommands.GO_BOTTOM));
elements.magnetOnButton.addEventListener('click', () => {
  sendCommand('MAGNET ON', { dedupeKey: 'magnet-command' });
});
elements.magnetOffButton.addEventListener('click', () => {
  sendCommand('MAGNET OFF', { dedupeKey: 'magnet-command' });
});
elements.wristSetAngleButton.addEventListener('click', () => {
  sendWristAngle(elements.wristAngleInput.value);
});
elements.wristAngleInput.addEventListener('keydown', (event) => {
  if (event.key === 'Enter') {
    event.preventDefault();
    sendWristAngle(elements.wristAngleInput.value);
  }
});
elements.wristCenterButton.addEventListener('click', () => {
  sendCommand('WRIST CENTER', { dedupeKey: 'wrist-angle' });
});
wristPresetButtons.forEach((button) => {
  button.addEventListener('click', () => {
    sendWristAngle(button.dataset.wristAngle);
  });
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
  if (!derivePermissions(state).zeroPrepare) return;
  if (!window.confirm('确认机械臂已在基准零位且保持失能？这只会临时应用标定，不会保存到 Flash。')) {
    return;
  }
  sendCommand('ZERO TEMPORARY');
});
elements.zeroConfirmButton.addEventListener('click', () => {
  if (!derivePermissions(state).zeroConfirm) return;
  if (!window.confirm('确认保存当前临时标定结果？以后上电会自动恢复该零位。')) {
    return;
  }
  sendCommand('ZERO SAVE');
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
  if (shouldDisplaySerialEvent(detail.event)) {
    log('RX <', detail.line, logKind);
  }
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
  if (detail.event.kind === 'lift-status' && detail.event.motion === 'STOPPED') {
    liftMotionActive = null;
  }
  if (detail.event.kind === 'paper-corner') {
    paperCaptureIndex = Math.min(
      paperCornerOrder.indexOf(detail.event.name) + 1,
      paperCornerOrder.length,
    );
  }
  if (detail.event.kind === 'paper-fit') {
    paperCalibrationActive = false;
    sendCommand('PAPER CALIBRATION STATUS', { dedupeKey: 'paper-status', quiet: true });
  }
  if (detail.event.kind === 'paper-status') {
    paperCaptureIndex = paperCornerCount(detail.event.mask);
    paperCalibrationActive = detail.event.state === 'STAGED'
      && paperCaptureIndex < paperCornerOrder.length;
  }
  if (detail.event.kind === 'error') {
    nextState = { ...nextState, zeroConfirmUntil: 0, targetValid: false };
  }
  if (detail.event.kind === 'ok' && ['ZEROED', 'CALIBRATION_TEMPORARY', 'CALIBRATION_SAVED']
    .includes(detail.event.message)) {
    sendCommand('STATUS', { dedupeKey: 'status' });
  }
  setState(nextState);
  void debugBridge.publishLine(detail, nextState);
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
