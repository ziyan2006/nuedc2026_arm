import test from 'node:test';
import assert from 'node:assert/strict';

import {
  forwardKinematics,
  inverseCandidates,
  solveTarget,
} from '../../web/arm-kinematics.mjs';

function closeTo(actual, expected, tolerance = 0.02) {
  assert.ok(
    Math.abs(actual - expected) <= tolerance,
    `${actual} differs from ${expected}`,
  );
}

test('straight arm reaches 303.88 mm', () => {
  const pose = forwardKinematics(0, 0);
  closeTo(pose.elbow.x, 151.94);
  closeTo(pose.elbow.y, 0);
  closeTo(pose.end.x, 303.88);
  closeTo(pose.end.y, 0);
});

test('inverse kinematics returns both elbow directions when available', () => {
  const candidates = inverseCandidates(151.94, 151.94);
  assert.equal(candidates.length, 2);
  assert.ok(candidates.some(({ j1, j2 }) => Math.abs(j1) < 0.1 && Math.abs(j2 - 90) < 0.1));
});

test('solver rejects unreachable and joint-limit targets', () => {
  assert.equal(solveTarget(304, 0, { j1: 0, j2: 0 }).reason, 'UNREACHABLE');
  assert.equal(solveTarget(-250, 0, { j1: 0, j2: 0 }).reachable, true);
  assert.equal(solveTarget(0, -250, { j1: 0, j2: 0 }).reason, 'JOINT_LIMIT');
});

test('solver selects solution nearest current joints', () => {
  const result = solveTarget(151.94, 151.94, { j1: 5, j2: 80 });
  assert.equal(result.reachable, true);
  closeTo(result.selected.j1, 0, 0.1);
  closeTo(result.selected.j2, 90, 0.1);
});
