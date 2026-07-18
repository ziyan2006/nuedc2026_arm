import test from 'node:test';
import assert from 'node:assert/strict';

import { ARM_CONFIG } from '../../web/arm-config.mjs';

test('configuration matches firmware', () => {
  assert.equal(ARM_CONFIG.link1Mm, 151.94);
  assert.equal(ARM_CONFIG.link2Mm, 151.94);
  assert.deepEqual(ARM_CONFIG.shoulderDeg, { min: 0, max: 180 });
  assert.deepEqual(ARM_CONFIG.elbowDeg, { min: -150, max: 150 });
  assert.equal(ARM_CONFIG.serial.baudRate, 115200);
  assert.deepEqual(ARM_CONFIG.polling, {
    movingMs: 200,
    idleMs: 500,
    hiddenMs: 1000,
  });
  assert.equal(ARM_CONFIG.staleAfterMs, 1500);
  assert.equal(ARM_CONFIG.telemetryMismatchMm, 5);
  assert.equal(ARM_CONFIG.workspace.maxReachSnapMm, 20);
});
