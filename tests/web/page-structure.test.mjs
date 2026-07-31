import test from 'node:test';
import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';

const requiredIds = [
  'connectionBadge',
  'connectButton',
  'bluetoothConnectButton',
  'disconnectButton',
  'enableButton',
  'disableButton',
  'stopButton',
  'statusButton',
  'zeroPrepareButton',
  'zeroConfirmButton',
  'zeroCountdown',
  'shoulderMotorOnline',
  'shoulderMotorAngle',
  'shoulderMotorError',
  'elbowMotorOnline',
  'elbowMotorAngle',
  'elbowMotorError',
  'liftReferenceTopButton',
  'liftMoveTopButton',
  'liftMoveBottomButton',
  'liftStatus',
  'magnetOnButton',
  'magnetOffButton',
  'magnetStatus',
  'wristAngleInput',
  'wristSetAngleButton',
  'wristCenterButton',
  'wristStatus',
  'wristPulse',
  'wristHolding',
  'workspace',
  'workspaceStage',
  'targetPopover',
  'targetReason',
  'targetCoordinates',
  'targetJoints',
  'cancelTargetButton',
  'confirmTargetButton',
  'controllerState',
  'faultValue',
  'j1Value',
  'j2Value',
  'xValue',
  'yValue',
  'elbowValue',
  'telemetryWarning',
  'commandForm',
  'commandInput',
  'clearLogButton',
  'serialLog',
  'paperStartButton',
  'paperCaptureButton',
  'paperSaveButton',
  'paperClearButton',
  'paperCornerLabel',
  'paperStatus',
  'paperMetrics',
  'paperCorners',
  'paperVerifyPoint',
  'paperVerifyButton',
  'shoulderPidReadButton',
  'shoulderPidApplyButton',
  'shoulderPidSaveButton',
  'shoulderAngleKpInput',
  'shoulderAngleKiInput',
  'shoulderSpeedKpInput',
  'shoulderSpeedKiInput',
  'shoulderIqKpInput',
  'shoulderIqKiInput',
  'elbowPidReadButton',
  'elbowPositionKpInput',
  'elbowPositionKiInput',
  'elbowPositionKdInput',
  'elbowSpeedKpInput',
  'elbowSpeedKiInput',
  'elbowSpeedKdInput',
  'elbowCurrentKpInput',
  'elbowCurrentKiInput',
  'elbowCurrentKdInput',
  'elbowPositionApplyButton',
  'elbowSpeedApplyButton',
  'elbowCurrentApplyButton',
  'elbowPidSaveButton',
  'gravityK1Input',
  'gravityK2Input',
  'gravityMaxInput',
  'gravityRampInput',
  'gravitySignInput',
  'gravityApplyButton',
  'gravityEnableButton',
  'gravityDisableButton',
  'gravityStatus',
];

test('page contains every application binding and safety wording', async () => {
  const html = await readFile(new URL('../../web/index.html', import.meta.url), 'utf8');
  for (const id of requiredIds) {
    assert.match(html, new RegExp(`id=["']${id}["']`), `missing #${id}`);
  }
  assert.match(html, /零位标定/);
  assert.match(html, /临时标定/);
  assert.match(html, /保持失能/);
  assert.match(html, /保存标定结果/);
  assert.match(html, /RMD-S-5005 · RS485/);
  assert.match(html, /MS4005 V3 · CAN/);
  assert.match(html, /A4 纸坐标标定/);
  assert.match(html, /LB → RB → RT → LT/);
  assert.match(html, /rel=["']icon["'][^>]*href=["']data:,["']/);
  assert.match(html, /肩部调参/);
  assert.match(html, /type="module" src="\.\/app\.mjs"/);
});

test('styles preserve three columns and visible emergency stop', async () => {
  const css = await readFile(new URL('../../web/styles.css', import.meta.url), 'utf8');
  assert.match(css, /\.console-grid\s*\{/);
  assert.match(css, /grid-template-columns/);
  assert.match(css, /\.danger\s*\{/);
  assert.match(css, /position:\s*sticky/);
  assert.match(css, /\.workspace-stage\s*\{[^}]*aspect-ratio:\s*760\s*\/\s*400/s);
  assert.match(css, /\.log-error\s*\{/);
  assert.match(css, /\[hidden\]\s*\{[^}]*display:\s*none/s);
  assert.match(css, /grid-template-columns:\s*260px\s+minmax\(500px,\s*1fr\)\s+310px/);
  assert.match(css, /\.motor-card-grid\s*\{/);
  assert.match(css, /\.motor-online\.connected\s*\{/);
  assert.match(css, /font-variant-numeric:\s*tabular-nums/);
  assert.match(css, /\.tuning-grid\s*\{/);
  assert.match(css, /\.gravity-status\s*\{/);
});

test('application source includes all safety commands and lifecycle hooks', async () => {
  const source = [
    await readFile(new URL('../../web/app.mjs', import.meta.url), 'utf8'),
    await readFile(new URL('../../web/app-logic.mjs', import.meta.url), 'utf8'),
  ].join('\n');
  for (const marker of [
    'ENABLE', 'DISABLE', 'STOP', 'STATUS', 'ZERO TEMPORARY', 'ZERO SAVE',
    'LIFT REFERENCE TOP', 'LIFT GO TOP', 'LIFT GO BOTTOM', 'LIFT STOP',
    'MAGNET ON', 'MAGNET OFF', 'MAGNET STATUS', 'PAPER CALIBRATION START',
    'PAPER CALIBRATION SAVE', 'PAPER CALIBRATION CLEAR', 'PAPER CAPTURE', 'PAPER GOTO', 'window.confirm',
    'MOTOR DIAG SHOULDER PID', 'MOTOR TUNE SHOULDER', 'MOTOR DIAG ELBOW PID',
    'MOTOR TUNE ELBOW', 'MOTOR TUNE SAVE ELBOW CONFIRM',
    'GRAVITY SET', 'GRAVITY ON', 'GRAVITY OFF',
    'visibilitychange', 'beforeunload', 'navigator.serial.getPorts', 'navigator.bluetooth',
  ]) {
    assert.ok(source.includes(marker), `missing app marker: ${marker}`);
  }
});

test('background polling is quiet and rendering is frame-coalesced', async () => {
  const source = await readFile(new URL('../../web/app.mjs', import.meta.url), 'utf8');
  assert.match(source, /sendCommand\('STATUS', \{ dedupeKey: 'status', quiet: true \}\)/);
  assert.match(source, /sendCommand\('LIFT STATUS', \{ dedupeKey: 'lift-status', quiet: true \}\)/);
  const pollBody = source.match(/function schedulePoll\(\) \{[\s\S]*?\n\}/)?.[0] ?? '';
  assert.doesNotMatch(pollBody, /WRIST STATUS/);
  assert.match(source, /shouldDisplaySerialEvent\(detail\.event\)/);
  assert.match(source, /requestAnimationFrame\(\(\) => \{/);
  assert.ok(source.includes('WRIST STATUS'));
  assert.ok(source.includes('WRIST CENTER'));
});
