import test from 'node:test';
import assert from 'node:assert/strict';

import {
  createControlState,
  derivePermissions,
  isStatusFresh,
  reduceFirmwareEvent,
} from '../../web/control-state.mjs';

test('unconnected UI only allows connect', () => {
  assert.deepEqual(derivePermissions(createControlState(), 0), {
    connect: true,
    disconnect: false,
    enable: false,
    disable: false,
    stop: false,
    status: false,
    selectTarget: false,
    confirmTarget: false,
    zeroPrepare: false,
    zeroConfirm: false,
    manualCommand: false,
  });
});

test('fresh READY status permits a valid target and zero preparation', () => {
  let state = {
    ...createControlState(),
    connected: true,
    pendingTarget: { x: 200, y: 80 },
    targetValid: true,
  };
  state = reduceFirmwareEvent(state, {
    kind: 'status',
    state: 'READY',
    x: 200,
    y: 80,
    j1: -18.4,
    j2: 92.3,
    fault: 0,
  }, 1000);

  const permissions = derivePermissions(state, 1200);
  assert.equal(permissions.selectTarget, true);
  assert.equal(permissions.confirmTarget, true);
  assert.equal(permissions.zeroPrepare, true);
  assert.equal(permissions.zeroConfirm, false);
});

test('READY without joint telemetry cannot select or confirm a target', () => {
  const state = {
    ...createControlState(),
    connected: true,
    controllerState: 'READY',
    fault: 0,
    lastStatusAt: 1000,
    pendingTarget: { x: 200, y: 80 },
    targetValid: true,
  };
  const permissions = derivePermissions(state, 1200);
  assert.equal(permissions.selectTarget, false);
  assert.equal(permissions.confirmTarget, false);
  assert.equal(permissions.zeroPrepare, true);
});

test('zero confirmation expires at the configured deadline', () => {
  const state = {
    ...createControlState(),
    connected: true,
    controllerState: 'READY',
    fault: 0,
    lastStatusAt: 1000,
    zeroConfirmUntil: 2200,
  };
  assert.equal(derivePermissions(state, 2100).zeroConfirm, true);
  assert.equal(derivePermissions(state, 2201).zeroConfirm, false);
});

test('moving fault and stale states preserve safety commands only', () => {
  for (const variant of [
    { controllerState: 'MOVING', fault: 0, lastStatusAt: 1000 },
    { controllerState: 'READY', fault: 1, lastStatusAt: 1000 },
    { controllerState: 'READY', fault: 0, lastStatusAt: 0 },
  ]) {
    const state = {
      ...createControlState(),
      connected: true,
      pendingTarget: { x: 10, y: 10 },
      targetValid: true,
      ...variant,
    };
    const permissions = derivePermissions(state, 2000);
    assert.equal(permissions.confirmTarget, false);
    assert.equal(permissions.stop, true);
    assert.equal(permissions.disable, true);
    assert.equal(permissions.status, true);
  }
});

test('partial status keeps prior valid telemetry values', () => {
  const initial = {
    ...createControlState(),
    connected: true,
    j1: 1,
    j2: 2,
    x: 3,
    y: 4,
    fault: 0,
  };
  const updated = reduceFirmwareEvent(initial, {
    kind: 'status',
    state: 'READY',
    y: 10,
  }, 1000);
  assert.deepEqual(
    { j1: updated.j1, j2: updated.j2, x: updated.x, y: updated.y, fault: updated.fault },
    { j1: 1, j2: 2, x: 3, y: 10, fault: 0 },
  );
  assert.equal(isStatusFresh(updated, 2500), true);
  assert.equal(isStatusFresh(updated, 2501), false);
});
