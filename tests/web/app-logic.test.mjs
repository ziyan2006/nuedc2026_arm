import test from 'node:test';
import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';

const appSource = await readFile(new URL('../../web/app.mjs', import.meta.url), 'utf8');

test('app wires the hidden debug bridge without adding UI', () => {
  assert.match(appSource, /import \{ DebugBridge \} from '\.\/debug-bridge\.mjs';/);
  assert.match(appSource, /const debugBridge = new DebugBridge\(\);/);
  assert.match(appSource, /debugBridge\.publishLine/);
  assert.match(appSource, /debugBridge\.publishError/);
  assert.match(appSource, /debugBridge\.publishConnection/);
  assert.match(appSource, /debugBridge\.start/);
  assert.doesNotMatch(appSource, /debugBridge.*appendChild|debugBridge.*innerHTML/);
});

test('motion completion keeps the workspace target preview visible', () => {
  const completionHandler = appSource.match(
    /if \(\['reached', 'settled-with-error'\]\.includes\(detail\.event\.kind\)\) \{[\s\S]*?\n  \}/,
  );

  assert.ok(completionHandler);
  assert.doesNotMatch(completionHandler[0], /resetTargetDisplay\(\)/);
  assert.match(completionHandler[0], /sendCommand\('STATUS'/);
});

import {
  connectionDisplay,
  formatPidGet,
  formatPidSave,
  formatPidSet,
  formatLiftHeight,
  formatGoto,
  getPollInterval,
  hasTelemetryMismatch,
  normalizeWorkspaceTarget,
  placeTargetPopover,
  shouldDisplaySerialEvent,
} from '../../web/app-logic.mjs';

test('poll interval follows visibility and controller state', () => {
  assert.equal(getPollInterval({ controllerState: 'MOVING' }, false), 200);
  assert.equal(getPollInterval({ controllerState: 'READY' }, false), 500);
  assert.equal(getPollInterval({ controllerState: 'MOVING' }, true), 1000);
});

test('routine telemetry stays out of the visible serial log', () => {
  assert.equal(shouldDisplaySerialEvent({ kind: 'status' }), false);
  assert.equal(shouldDisplaySerialEvent({ kind: 'motor-status' }), false);
  assert.equal(shouldDisplaySerialEvent({ kind: 'lift-status' }), false);
  assert.equal(shouldDisplaySerialEvent({ kind: 'magnet-status' }), false);
  assert.equal(shouldDisplaySerialEvent({ kind: 'wrist-status' }), false);
  assert.equal(shouldDisplaySerialEvent({ kind: 'moving' }), true);
  assert.equal(shouldDisplaySerialEvent({ kind: 'error' }), true);
});

test('connection display distinguishes waiting, fresh, and stale states', () => {
  assert.deepEqual(connectionDisplay({ connected: false, lastStatusAt: 0 }, 1000), {
    label: '未连接', stale: false,
  });
  assert.deepEqual(connectionDisplay({ connected: true, lastStatusAt: 0 }, 1000), {
    label: '等待状态', stale: false,
  });
  assert.deepEqual(connectionDisplay({ connected: true, lastStatusAt: 1000 }, 1200), {
    label: '已连接', stale: false,
  });
  assert.deepEqual(connectionDisplay({ connected: true, lastStatusAt: 1000 }, 2600), {
    label: '状态过期', stale: true,
  });
});

test('GOTO formatting uses one decimal place', () => {
  assert.equal(formatGoto({ x: 200.04, y: -80.06 }), 'GOTO 200.0 -80.1');
});

test('PID command formatting matches firmware grammar', () => {
  assert.equal(formatPidGet('SHOULDER'), 'PID GET SHOULDER');
  assert.equal(formatPidSet('ELBOW', 'POSITION', 'KI', 7),
    'PID SET ELBOW POSITION KI 7');
  assert.equal(formatPidSave('SHOULDER'), 'PID SAVE SHOULDER CONFIRM');
});

test('lift-height formatting validates and preserves one decimal place', () => {
  assert.equal(formatLiftHeight(42.54), 'LIFT HEIGHT 42.5');
  assert.equal(formatLiftHeight(-1), null);
  assert.equal(formatLiftHeight(Number.NaN), null);
});

test('telemetry mismatch compares joint-derived and reported endpoints', () => {
  assert.equal(hasTelemetryMismatch({ j1: 0, j2: 0, x: 245.38, y: 0 }), false);
  assert.equal(hasTelemetryMismatch({ j1: 0, j2: 0, x: 290, y: 0 }), true);
  assert.equal(hasTelemetryMismatch({ j1: null, j2: 0, x: 290, y: 0 }), false);
});

test('target popover stays near the point and flips at top-right edges', () => {
  assert.deepEqual(
    placeTargetPopover(
      { x: 200, y: 200 },
      { width: 120, height: 80 },
      { width: 500, height: 400 },
    ),
    { left: 212, top: 108 },
  );
  assert.deepEqual(
    placeTargetPopover(
      { x: 480, y: 20 },
      { width: 120, height: 80 },
      { width: 500, height: 400 },
    ),
    { left: 348, top: 32 },
  );
});

test('workspace targets snap only near the maximum reach', () => {
  assert.deepEqual(
    normalizeWorkspaceTarget({ x: 245.38, y: 0 }),
    { accepted: true, snapped: false, target: { x: 245.38, y: 0 } },
  );

  const snapped = normalizeWorkspaceTarget({ x: 255.38, y: 0 });
  assert.equal(snapped.accepted, true);
  assert.equal(snapped.snapped, true);
  assert.ok(Math.abs(snapped.target.x - 245.38) < 1e-6);
  assert.ok(Math.abs(snapped.target.y) < 1e-6);

  assert.deepEqual(
    normalizeWorkspaceTarget({ x: 266, y: 0 }),
    { accepted: false, snapped: false, target: null, reason: 'UNREACHABLE' },
  );
  assert.deepEqual(
    normalizeWorkspaceTarget({ x: 300, y: -1 }),
    { accepted: false, snapped: false, target: null, reason: 'LOWER_HALF_PLANE' },
  );
});
