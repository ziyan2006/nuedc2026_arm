import test from 'node:test';
import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';

const requiredIds = [
  'connectionBadge',
  'connectButton',
  'disconnectButton',
  'enableButton',
  'disableButton',
  'stopButton',
  'statusButton',
  'zeroPrepareButton',
  'zeroConfirmButton',
  'zeroCountdown',
  'pidJointSelect',
  'pidReadButton',
  'pidSpeedKpInput',
  'pidSpeedKiInput',
  'pidPositionKpInput',
  'pidPositionKiInput',
  'pidSpeedKpApplyButton',
  'pidSpeedKiApplyButton',
  'pidPositionKpApplyButton',
  'pidPositionKiApplyButton',
  'pidSaveButton',
  'pidStatus',
  'liftHeightInput',
  'liftUpButton',
  'liftDownButton',
  'liftStatus',
  'magnetOnButton',
  'magnetOffButton',
  'magnetStatus',
  'wristTargetInput',
  'wristEnableButton',
  'wristDisableButton',
  'wristZeroButton',
  'wristStopButton',
  'wristGotoButton',
  'wristStatus',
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
];

test('page contains every application binding and safety wording', async () => {
  const html = await readFile(new URL('../../web/index.html', import.meta.url), 'utf8');
  for (const id of requiredIds) {
    assert.match(html, new RegExp(`id=["']${id}["']`), `missing #${id}`);
  }
  assert.match(html, /零位标定/);
  assert.match(html, /不会自动运动/);
  assert.match(html, /保持失能/);
  assert.match(html, /保存到设备/);
  assert.match(html, /振荡/);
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
  assert.match(css, /\.pid-field-grid input\s*\{[^}]*text-align:\s*center/s);
  assert.match(css, /font-variant-numeric:\s*tabular-nums/);
  assert.match(css, /::-webkit-inner-spin-button/);
});

test('application source includes all safety commands and lifecycle hooks', async () => {
  const source = [
    await readFile(new URL('../../web/app.mjs', import.meta.url), 'utf8'),
    await readFile(new URL('../../web/app-logic.mjs', import.meta.url), 'utf8'),
  ].join('\n');
  for (const marker of [
    'ENABLE', 'DISABLE', 'STOP', 'STATUS', 'ZERO PREPARE', 'ZERO CONFIRM',
    'PID GET', 'PID SET', 'PID SAVE', 'LIFT UP', 'LIFT DOWN', 'LIFT STOP',
    'LIFT HEIGHT', 'MAGNET ON', 'MAGNET OFF', 'MAGNET STATUS',
    'WRIST ENABLE', 'WRIST DISABLE', 'WRIST STOP', 'WRIST ZERO', 'WRIST GOTO', 'WRIST STATUS',
    'pointerdown', 'pointerup', 'pointercancel', 'window.confirm',
    'visibilitychange', 'beforeunload', 'navigator.serial.getPorts',
  ]) {
    assert.ok(source.includes(marker), `missing app marker: ${marker}`);
  }
});
