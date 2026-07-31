import { ARM_CONFIG } from './arm-config.mjs';

export function createControlState() {
  return {
    connected: false,
    controllerState: 'UNKNOWN',
    calibration: 'NONE',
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
    motors: {
      shoulder: {
        type: 'RMD-S-5005',
        bus: 'RS485',
        online: false,
        angle: null,
        error: null,
      },
      elbow: {
        type: 'MS4005V3',
        bus: 'CAN',
        online: false,
        angle: null,
        error: null,
      },
    },
    pid: {
      shoulder: {
        angleKp: null,
        angleKi: null,
        speedKp: null,
        speedKi: null,
        iqKp: null,
        iqKi: null,
      },
      elbow: {
        position: { kp: null, ki: null, kd: null },
        speed: { kp: null, ki: null, kd: null },
        current: { kp: null, ki: null, kd: null },
      },
    },
    gravity: {
      enabled: false,
      link1GainDeg: 0,
      link2GainDeg: 0,
      maxBiasDeg: 4,
      rampDegPerS: 2,
      sign: -1,
      biasDeg: 0,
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
    wrist: {
      angle: null,
      pulseUs: null,
      holding: false,
    },
    paper: {
      state: 'NONE',
      mask: 0,
      scale: null,
      rotation: null,
      rms: null,
      maxError: null,
      corners: { LB: null, RB: null, RT: null, LT: null },
    },
  };
}

export function reduceFirmwareEvent(state, event, now = Date.now()) {
  if (event.kind === 'status') {
    return {
      ...state,
      controllerState: event.state,
      calibration: event.calibration ?? state.calibration,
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

  if (event.kind === 'motor-status') {
    return {
      ...state,
      motors: {
        shoulder: { ...event.shoulder },
        elbow: { ...event.elbow },
      },
    };
  }

  if (event.kind === 'rmd-pid') {
    return {
      ...state,
      pid: {
        ...state.pid,
        shoulder: {
          angleKp: event.angleKp,
          angleKi: event.angleKi,
          speedKp: event.speedKp,
          speedKi: event.speedKi,
          iqKp: event.iqKp,
          iqKi: event.iqKi,
        },
      },
    };
  }

  if (event.kind === 'elbow-pid') {
    const loop = event.loop.toLowerCase();
    if (!Object.hasOwn(state.pid.elbow, loop)) return state;
    return {
      ...state,
      pid: {
        ...state.pid,
        elbow: {
          ...state.pid.elbow,
          [loop]: {
            kp: event.kp,
            ki: event.ki,
            kd: event.kd,
          },
        },
      },
    };
  }

  if (event.kind === 'gravity-status') {
    return {
      ...state,
      gravity: {
        enabled: event.enabled,
        link1GainDeg: event.link1GainDeg,
        link2GainDeg: event.link2GainDeg,
        maxBiasDeg: event.maxBiasDeg,
        rampDegPerS: event.rampDegPerS,
        sign: event.sign,
        biasDeg: event.biasDeg,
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

  if (event.kind === 'wrist-status') {
    return {
      ...state,
      wrist: {
        angle: event.angle,
        pulseUs: event.pulseUs,
        holding: event.holding,
      },
    };
  }

  if (event.kind === 'paper-status') {
    return {
      ...state,
      paper: {
        state: event.state,
        mask: event.mask,
        scale: event.scale,
        rotation: event.rotation,
        rms: event.rms,
        maxError: event.maxError,
        corners: event.corners,
      },
    };
  }

  if (event.kind === 'paper-corner') {
    return {
      ...state,
      paper: {
        ...state.paper,
        state: 'STAGED',
        corners: {
          ...state.paper.corners,
          [event.name]: { x: event.x, y: event.y },
        },
      },
    };
  }

  if (event.kind === 'paper-fit') {
    return {
      ...state,
      paper: {
        ...state.paper,
        state: 'STAGED',
        scale: event.scale,
        rotation: event.rotation,
        rms: event.rms,
        maxError: event.maxError,
      },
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
  const disabled = safe && state.controllerState === 'DISABLED';
  const calibrated = ['TEMPORARY', 'SAVED'].includes(state.calibration);
  const jointTelemetryReady = (
    Number.isFinite(state.j1)
    && Number.isFinite(state.j2)
  );

  return {
    connect: false,
    disconnect: true,
    enable: disabled && calibrated,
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
    zeroConfirm: disabled && state.calibration === 'TEMPORARY',
    manualCommand: true,
  };
}
