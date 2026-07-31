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

export function shouldDisplaySerialEvent(event) {
  return ![
    'status',
    'motor-status',
    'rmd-pid',
    'gravity-status',
    'lift-status',
    'magnet-status',
    'wrist-status',
    'paper-status',
  ].includes(event?.kind);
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

export function formatPidGet(joint) {
  return `PID GET ${joint}`;
}

export function formatPidSet(joint, loop, term, value) {
  return `PID SET ${joint} ${loop} ${term} ${value}`;
}

export function formatPidSave(joint) {
  return `PID SAVE ${joint} CONFIRM`;
}

export function formatLiftHeight(heightMm) {
  const value = Number(heightMm);
  if (!Number.isFinite(value) || value < 0 || value > 10000) {
    return null;
  }
  return `LIFT HEIGHT ${value.toFixed(1)}`;
}

export function normalizeWorkspaceTarget(point) {
  if (!Number.isFinite(point.x) || !Number.isFinite(point.y)) {
    return { accepted: false, snapped: false, target: null, reason: 'UNREACHABLE' };
  }
  if (point.y < 0) {
    return { accepted: false, snapped: false, target: null, reason: 'LOWER_HALF_PLANE' };
  }

  const maximumReach = ARM_CONFIG.link1Mm + ARM_CONFIG.link2Mm;
  const radius = Math.hypot(point.x, point.y);
  if (radius <= maximumReach) {
    return { accepted: true, snapped: false, target: { x: point.x, y: point.y } };
  }
  if (radius > maximumReach + ARM_CONFIG.workspace.maxReachSnapMm) {
    return { accepted: false, snapped: false, target: null, reason: 'UNREACHABLE' };
  }

  const scale = maximumReach / radius;
  return {
    accepted: true,
    snapped: true,
    target: { x: point.x * scale, y: point.y * scale },
  };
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

export function placeTargetPopover(
  anchor,
  panel,
  container,
  gap = 12,
  padding = 8,
) {
  let left = anchor.x + gap;
  let top = anchor.y - panel.height - gap;

  if (left + panel.width > container.width - padding) {
    left = anchor.x - panel.width - gap;
  }
  if (top < padding) {
    top = anchor.y + gap;
  }

  return {
    left: Math.max(padding, Math.min(left, container.width - panel.width - padding)),
    top: Math.max(padding, Math.min(top, container.height - panel.height - padding)),
  };
}
