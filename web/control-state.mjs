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
    zeroConfirmUntil: 0,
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
    return { ...state, controllerState: 'MOVING' };
  }

  if (event.kind === 'reached') {
    return {
      ...state,
      pendingTarget: null,
      targetValid: false,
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
      manualCommand: false,
    };
  }

  const fresh = isStatusFresh(state, now);
  const safe = fresh && state.fault === 0;
  const ready = safe && state.controllerState === 'READY';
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
    zeroPrepare: ready,
    zeroConfirm: ready && now <= state.zeroConfirmUntil,
    manualCommand: true,
  };
}
