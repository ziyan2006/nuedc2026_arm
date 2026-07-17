import { ARM_CONFIG } from './arm-config.mjs';
import { forwardKinematics } from './arm-kinematics.mjs';
import { isStatusFresh } from './control-state.mjs';

export function getPollInterval(state, hidden) {
  if (hidden) {
    return ARM_CONFIG.polling.hiddenMs;
  }
  return state.controllerState === 'MOVING'
    ? ARM_CONFIG.polling.movingMs
    : ARM_CONFIG.polling.idleMs;
}

export function connectionDisplay(state, now = Date.now()) {
  if (!state.connected) {
    return { label: '未连接', stale: false };
  }
  if (state.lastStatusAt === 0) {
    return { label: '等待状态', stale: false };
  }
  if (!isStatusFresh(state, now)) {
    return { label: '状态过期', stale: true };
  }
  return { label: '已连接', stale: false };
}

export function formatGoto(target) {
  return `GOTO ${target.x.toFixed(1)} ${target.y.toFixed(1)}`;
}

export function hasTelemetryMismatch(state) {
  if (![
    state.j1,
    state.j2,
    state.x,
    state.y,
  ].every(Number.isFinite)) {
    return false;
  }

  const calculated = forwardKinematics(state.j1, state.j2).end;
  return Math.hypot(
    calculated.x - state.x,
    calculated.y - state.y,
  ) > ARM_CONFIG.telemetryMismatchMm;
}
