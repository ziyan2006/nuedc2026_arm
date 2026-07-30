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
    pidTune: false,
    manualCommand: false,
  });
});

test('magnet status is retained independently of arm enable state', () => {
  const state = reduceFirmwareEvent(
    createControlState(),
    { kind: 'magnet-status', active: true },
  );

  assert.equal(state.magnet.active, true);
});

test('stepper lift telemetry preserves reference, target, and limit state', () => {
  const state = reduceFirmwareEvent(createControlState(), {
    kind: 'lift-status',
    motion: 'STOPPED',
    active: false,
    limitsEnabled: true,
    reference: 'TOP',
    endpoint: 'BOTTOM',
    positionSteps: 0,
    targetSteps: 0,
    rateHz: 0,
    lowerLimitActive: true,
    upperLimitActive: false,
    heightMm: null,
  });

  assert.equal(state.lift.reference, 'TOP');
  assert.equal(state.lift.endpoint, 'BOTTOM');
  assert.equal(state.lift.positionSteps, 0);
  assert.equal(state.lift.targetSteps, 0);
  assert.equal(state.lift.rateHz, 0);
  assert.equal(state.lift.lowerLimitActive, true);
  assert.equal(state.lift.upperLimitActive, false);
});

test('fresh READY status permits a valid target but not zero preparation', () => {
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
  assert.equal(permissions.zeroPrepare, false);
  assert.equal(permissions.zeroConfirm, false);
});

test('fresh DISABLED status permits zero preparation and PID tuning', () => {
  const state = {
    ...createControlState(),
    connected: true,
    controllerState: 'DISABLED',
    fault: 0,
    lastStatusAt: 1000,
  };

  const permissions = derivePermissions(state, 1200);
  assert.equal(permissions.enable, true);
  assert.equal(permissions.zeroPrepare, true);
  assert.equal(permissions.zeroConfirm, false);
  assert.equal(permissions.pidTune, true);
  assert.equal(permissions.selectTarget, false);
});

test('fresh READY status blocks PID tuning', () => {
  const state = {
    ...createControlState(),
    connected: true,
    controllerState: 'READY',
    fault: 0,
    lastStatusAt: 1000,
  };

  assert.equal(derivePermissions(state, 1200).pidTune, false);
});

test('PID feedback is retained independently for shoulder and elbow', () => {
  let state = reduceFirmwareEvent(createControlState(), {
    kind: 'pid',
    joint: 'SHOULDER',
    speedKp: 10,
    speedKi: 9,
    positionKp: 50,
    positionKi: 5,
  });
  state = reduceFirmwareEvent(state, {
    kind: 'pid',
    joint: 'ELBOW',
    speedKp: 11,
    speedKi: 8,
    positionKp: 45,
    positionKi: 4,
  });

  assert.deepEqual(state.pid.SHOULDER, {
    speedKp: 10,
    speedKi: 9,
    positionKp: 50,
    positionKi: 5,
  });
  assert.equal(state.pid.ELBOW.speedKi, 8);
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
  assert.equal(permissions.zeroPrepare, false);
});

test('zero confirmation expires at the configured deadline', () => {
  const state = {
    ...createControlState(),
    connected: true,
    controllerState: 'ZERO_PENDING',
    fault: 0,
    lastStatusAt: 1000,
    zeroConfirmUntil: 2200,
  };
  assert.equal(derivePermissions(state, 2100).zeroConfirm, true);
  assert.equal(derivePermissions(state, 2201).zeroConfirm, false);
});

test('ZERO_PENDING keeps zero confirmation available during the deadline', () => {
  const state = {
    ...createControlState(),
    connected: true,
    controllerState: 'ZERO_PENDING',
    fault: 0,
    lastStatusAt: 1000,
    pendingTarget: { x: 200, y: 80 },
    targetValid: true,
    zeroConfirmUntil: 2200,
  };

  const permissions = derivePermissions(state, 2100);
  assert.equal(permissions.zeroConfirm, true);
  assert.equal(permissions.zeroPrepare, false);
  assert.equal(permissions.selectTarget, false);
  assert.equal(permissions.confirmTarget, false);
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

test('settled warning persists until a new motion or exact reach', () => {
  let state = reduceFirmwareEvent(createControlState(), {
    kind: 'settled-with-error',
  });
  assert.equal(state.motionWarning, 'SETTLED_WITH_ERROR');

  state = reduceFirmwareEvent(state, {
    kind: 'status',
    state: 'READY',
    fault: 0,
  }, 1000);
  assert.equal(state.motionWarning, 'SETTLED_WITH_ERROR');

  state = reduceFirmwareEvent(state, { kind: 'moving' });
  assert.equal(state.motionWarning, null);

  state = reduceFirmwareEvent({
    ...state,
    motionWarning: 'SETTLED_WITH_ERROR',
  }, { kind: 'reached' });
  assert.equal(state.motionWarning, null);
});

test('motion completion retains the displayed target but disables confirmation', () => {
  const target = { x: 280, y: 0 };

  for (const event of [
    { kind: 'reached' },
    { kind: 'settled-with-error' },
  ]) {
    const state = reduceFirmwareEvent({
      ...createControlState(),
      pendingTarget: target,
      targetValid: true,
    }, event);

    assert.deepEqual(state.pendingTarget, target);
    assert.equal(state.targetValid, false);
  }
});
