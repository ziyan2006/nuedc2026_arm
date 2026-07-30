import { ARM_CONFIG } from './arm-config.mjs';

export function createControlState() {
  return {
    connected: false,
    controllerState: 'UNKNOWN',
    fault: null,
    j1: null,
    j2: null,
    x: null,
    y: null,
    lastStatusAt: 0,
    pendingTarget: null,
    targetValid: false,
    motionWarning: null,
    zeroConfirmUntil: 0,
    pid: {
      SHOULDER: null,
      ELBOW: null,
    },
    lift: {
      motion: 'STOPPED',
      active: false,
      limitsEnabled: true,
      reference: 'NONE',
      endpoint: 'UNKNOWN',
      positionSteps: null,
      targetSteps: null,
      rateHz: null,
      lowerLimitActive: false,
      upperLimitActive: false,
      heightMm: null,
    },
    magnet: {
      active: null,
    },
  };
}

export function reduceFirmwareEvent(state, event, now = Date.now()) {
  if (event.kind === 'status') {
    return {
      ...state,
      controllerState: event.state,
      fault: event.fault ?? state.fault,
      j1: event.j1 ?? state.j1,
      j2: event.j2 ?? state.j2,
      x: event.x ?? state.x,
      y: event.y ?? state.y,
      lastStatusAt: now,
    };
  }

  if (event.kind === 'moving') {
    return { ...state, controllerState: 'MOVING', motionWarning: null };
  }

  if (event.kind === 'reached') {
    return {
      ...state,
      targetValid: false,
      motionWarning: null,
    };
  }

  if (event.kind === 'settled-with-error') {
    return {
      ...state,
      targetValid: false,
      motionWarning: 'SETTLED_WITH_ERROR',
    };
  }

  if (event.kind === 'pid') {
    return {
      ...state,
      pid: {
        ...state.pid,
        [event.joint]: {
          speedKp: event.speedKp,
          speedKi: event.speedKi,
          positionKp: event.positionKp,
          positionKi: event.positionKi,
        },
      },
    };
  }

  if (event.kind === 'lift-status') {
    return {
      ...state,
      lift: {
        motion: event.motion,
        active: event.active,
        limitsEnabled: event.limitsEnabled ?? state.lift.limitsEnabled,
        reference: event.reference ?? state.lift.reference,
        endpoint: event.endpoint ?? state.lift.endpoint,
        positionSteps: event.positionSteps,
        targetSteps: event.targetSteps,
        rateHz: event.rateHz,
        lowerLimitActive: event.lowerLimitActive,
        upperLimitActive: event.upperLimitActive,
        heightMm: event.heightMm,
      },
    };
  }

  if (event.kind === 'magnet-status') {
    return {
      ...state,
      magnet: { active: event.active },
    };
  }

  return state;
}

export function isStatusFresh(state, now = Date.now()) {
  return (
    state.lastStatusAt > 0
    && now - state.lastStatusAt <= ARM_CONFIG.staleAfterMs
  );
}

export function derivePermissions(state, now = Date.now()) {
  if (!state.connected) {
    return {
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
    };
  }

  const fresh = isStatusFresh(state, now);
  const safe = fresh && state.fault === 0;
  const ready = safe && state.controllerState === 'READY';
  const disabled = safe && state.controllerState === 'DISABLED';
  const zeroPending = safe && state.controllerState === 'ZERO_PENDING';
  const jointTelemetryReady = (
    Number.isFinite(state.j1)
    && Number.isFinite(state.j2)
  );

  return {
    connect: false,
    disconnect: true,
    enable: fresh && state.controllerState === 'DISABLED',
    disable: true,
    stop: true,
    status: true,
    selectTarget: ready && jointTelemetryReady,
    confirmTarget: (
      ready
      && jointTelemetryReady
      && state.targetValid
      && state.pendingTarget !== null
    ),
    zeroPrepare: disabled,
    zeroConfirm: zeroPending && now <= state.zeroConfirmUntil,
    pidTune: disabled,
    manualCommand: true,
  };
}
