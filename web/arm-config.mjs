export const ARM_CONFIG = Object.freeze({
  link1Mm: 122.69,
  link2Mm: 122.69,
  shoulderDeg: Object.freeze({ min: 0, max: 180 }),
  elbowDeg: Object.freeze({ min: -150, max: 150 }),
  serial: Object.freeze({ baudRate: 115200 }),
  polling: Object.freeze({ movingMs: 200, idleMs: 500, hiddenMs: 1000 }),
  staleAfterMs: 1500,
  telemetryMismatchMm: 5,
  workspace: Object.freeze({ paddingMm: 24, sampleStepDeg: 2, maxReachSnapMm: 20 }),
});
