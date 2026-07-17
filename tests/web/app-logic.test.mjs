import test from 'node:test';
import assert from 'node:assert/strict';

import {
  connectionDisplay,
  formatGoto,
  getPollInterval,
  hasTelemetryMismatch,
} from '../../web/app-logic.mjs';

test('poll interval follows visibility and controller state', () => {
  assert.equal(getPollInterval({ controllerState: 'MOVING' }, false), 200);
  assert.equal(getPollInterval({ controllerState: 'READY' }, false), 500);
  assert.equal(getPollInterval({ controllerState: 'MOVING' }, true), 1000);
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

test('telemetry mismatch compares joint-derived and reported endpoints', () => {
  assert.equal(hasTelemetryMismatch({ j1: 0, j2: 0, x: 303.88, y: 0 }), false);
  assert.equal(hasTelemetryMismatch({ j1: 0, j2: 0, x: 290, y: 0 }), true);
  assert.equal(hasTelemetryMismatch({ j1: null, j2: 0, x: 290, y: 0 }), false);
});
