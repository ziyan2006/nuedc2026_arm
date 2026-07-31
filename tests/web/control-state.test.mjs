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

test('magnet status is retained independently of arm enable state', () => {
  const state = reduceFirmwareEvent(
    createControlState(),
    { kind: 'magnet-status', active: true },
  );

  assert.equal(state.magnet.active, true);
});

test('wrist status is retained independently', () => {
  const state = reduceFirmwareEvent(
    createControlState(),
    { kind: 'wrist-status', angle: 135, pulseUs: 1500, holding: true },
  );

  assert.deepEqual(state.wrist, {
    angle: 135,
    pulseUs: 1500,
    holding: true,
  });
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

test('fresh DISABLED status permits zero preparation', () => {
  const state = {
    ...createControlState(),
    connected: true,
    controllerState: 'DISABLED',
    calibration: 'SAVED',
    fault: 0,
    lastStatusAt: 1000,
  };

  const permissions = derivePermissions(state, 1200);
  assert.equal(permissions.enable, true);
  assert.equal(permissions.zeroPrepare, true);
  assert.equal(permissions.zeroConfirm, false);
  assert.equal(permissions.selectTarget, false);
});

test('status telemetry retains firmware calibration state', () => {
  const state = reduceFirmwareEvent(createControlState(), {
    kind: 'status',
    state: 'DISABLED',
    calibration: 'TEMPORARY',
    fault: 0,
  });

  assert.equal(state.calibration, 'TEMPORARY');
});

test('motor feedback is retained independently for shoulder and elbow', () => {
  const state = reduceFirmwareEvent(createControlState(), {
    kind: 'motor-status',
    shoulder: {
      type: 'RMD-S-5005',
      bus: 'RS485',
      online: true,
      angle: 12.3,
      error: 0,
    },
    elbow: {
      type: 'MS4005V3',
      bus: 'CAN',
      online: false,
      angle: -4.5,
      error: 7,
    },
  });

  assert.deepEqual(state.motors.shoulder, {
    type: 'RMD-S-5005',
    bus: 'RS485',
    online: true,
    angle: 12.3,
    error: 0,
  });
  assert.deepEqual(state.motors.elbow, {
    type: 'MS4005V3',
    bus: 'CAN',
    online: false,
    angle: -4.5,
    error: 7,
  });
});

test('shoulder tuning and gravity telemetry are retained', () => {
  let state = reduceFirmwareEvent(createControlState(), {
    kind: 'rmd-pid',
    angleKp: 40,
    angleKi: 0,
    speedKp: 20,
    speedKi: 5,
    iqKp: 0,
    iqKi: 0,
  });
  state = reduceFirmwareEvent(state, {
    kind: 'gravity-status',
    enabled: true,
    link1GainDeg: 1.5,
    link2GainDeg: 0.8,
    maxBiasDeg: 4,
    rampDegPerS: 2,
    sign: -1,
    biasDeg: -0.6,
  });

  assert.deepEqual(state.pid.shoulder, {
    angleKp: 40,
    angleKi: 0,
    speedKp: 20,
    speedKi: 5,
    iqKp: 0,
    iqKi: 0,
  });
  assert.equal(state.gravity.enabled, true);
  assert.equal(state.gravity.biasDeg, -0.6);
});

test('elbow PID telemetry is retained independently for each loop', () => {
  let state = reduceFirmwareEvent(createControlState(), {
    kind: 'elbow-pid', loop: 'POSITION', kp: 10, ki: 2, kd: 1,
  });
  state = reduceFirmwareEvent(state, {
    kind: 'elbow-pid', loop: 'SPEED', kp: 300, ki: 50, kd: 5,
  });

  assert.deepEqual(state.pid.elbow.position, { kp: 10, ki: 2, kd: 1 });
  assert.deepEqual(state.pid.elbow.speed, { kp: 300, ki: 50, kd: 5 });
  assert.deepEqual(state.pid.elbow.current, { kp: null, ki: null, kd: null });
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

test('temporary calibration permits saving and enabling', () => {
  const state = {
    ...createControlState(),
    connected: true,
    controllerState: 'DISABLED',
    calibration: 'TEMPORARY',
    fault: 0,
    lastStatusAt: 1000,
  };
  const permissions = derivePermissions(state, 1200);
  assert.equal(permissions.enable, true);
  assert.equal(permissions.zeroPrepare, true);
  assert.equal(permissions.zeroConfirm, true);
});

test('unconfigured calibration blocks enabling but permits temporary calibration', () => {
  const state = {
    ...createControlState(),
    connected: true,
    controllerState: 'DISABLED',
    calibration: 'NONE',
    fault: 0,
    lastStatusAt: 1000,
  };

  const permissions = derivePermissions(state, 1200);
  assert.equal(permissions.enable, false);
  assert.equal(permissions.zeroPrepare, true);
  assert.equal(permissions.zeroConfirm, false);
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


test('paper calibration telemetry is retained for the wizard and workspace overlay', () => {
  const event = {
    kind: 'paper-status',
    state: 'SAVED',
    mask: 15,
    scale: 1,
    rotation: 8.5,
    rms: 1.1,
    maxError: 2.2,
    corners: {
      LB: { x: 1, y: 2 },
      RB: { x: 3, y: 4 },
      RT: { x: 5, y: 6 },
      LT: { x: 7, y: 8 },
    },
  };
  const state = reduceFirmwareEvent(createControlState(), event);
  assert.deepEqual(state.paper, {
    state: 'SAVED',
    mask: 15,
    scale: 1,
    rotation: 8.5,
    rms: 1.1,
    maxError: 2.2,
    corners: event.corners,
  });
});
