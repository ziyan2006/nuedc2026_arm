import { ARM_CONFIG } from './arm-config.mjs';

const DEG_TO_RAD = Math.PI / 180;
const RAD_TO_DEG = 180 / Math.PI;
const EPSILON = 1e-6;

function within(value, range) {
  return value >= range.min - EPSILON && value <= range.max + EPSILON;
}

function angularDistance(candidate, current) {
  return Math.abs(candidate.j1 - current.j1) + Math.abs(candidate.j2 - current.j2);
}

export function forwardKinematics(j1Deg, j2Deg) {
  const j1Rad = j1Deg * DEG_TO_RAD;
  const combinedRad = (j1Deg + j2Deg) * DEG_TO_RAD;
  const elbow = {
    x: ARM_CONFIG.link1Mm * Math.cos(j1Rad),
    y: ARM_CONFIG.link1Mm * Math.sin(j1Rad),
  };

  return {
    elbow,
    end: {
      x: elbow.x + ARM_CONFIG.link2Mm * Math.cos(combinedRad),
      y: elbow.y + ARM_CONFIG.link2Mm * Math.sin(combinedRad),
    },
  };
}

export function inverseCandidates(x, y) {
  const { link1Mm: link1, link2Mm: link2 } = ARM_CONFIG;
  const cosine = (
    x * x + y * y - link1 * link1 - link2 * link2
  ) / (2 * link1 * link2);

  if (cosine < -1 - EPSILON || cosine > 1 + EPSILON) {
    return [];
  }

  const clampedCosine = Math.max(-1, Math.min(1, cosine));
  const elbowMagnitude = Math.acos(clampedCosine);

  return [elbowMagnitude, -elbowMagnitude].map((j2Rad) => ({
    j1: (
      Math.atan2(y, x)
      - Math.atan2(
        link2 * Math.sin(j2Rad),
        link1 + link2 * Math.cos(j2Rad),
      )
    ) * RAD_TO_DEG,
    j2: j2Rad * RAD_TO_DEG,
  }));
}

export function solveTarget(x, y, current) {
  const rawCandidates = inverseCandidates(x, y);
  if (rawCandidates.length === 0) {
    return {
      reachable: false,
      reason: 'UNREACHABLE',
      candidates: [],
      selected: null,
    };
  }

  const candidates = rawCandidates
    .filter(({ j1, j2 }) => (
      within(j1, ARM_CONFIG.shoulderDeg)
      && within(j2, ARM_CONFIG.elbowDeg)
    ))
    .sort((left, right) => (
      angularDistance(left, current) - angularDistance(right, current)
    ));

  if (candidates.length === 0) {
    return {
      reachable: false,
      reason: 'JOINT_LIMIT',
      candidates: [],
      selected: null,
    };
  }

  return {
    reachable: true,
    reason: null,
    candidates,
    selected: candidates[0],
  };
}
