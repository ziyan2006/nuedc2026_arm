import test from 'node:test';
import assert from 'node:assert/strict';

import {
  LineDecoder,
  parseFirmwareLine,
} from '../../web/serial-protocol.mjs';

test('decoder handles split and joined CR LF', () => {
  const decoder = new LineDecoder();
  assert.deepEqual(decoder.push('STATUS REA'), []);
  assert.deepEqual(
    decoder.push('DY\r\nOK REACHED\nERR BUSY\r'),
    ['STATUS READY', 'OK REACHED', 'ERR BUSY'],
  );
  assert.deepEqual(decoder.push('\n'), []);
});

test('status parser accepts arbitrary field order', () => {
  assert.deepEqual(
    parseFirmwareLine('STATUS READY J2=12.1 X=302.0 FAULT=0 Y=10.3 J1=-4.1'),
    {
      kind: 'status',
      state: 'READY',
      j2: 12.1,
      x: 302,
      fault: 0,
      y: 10.3,
      j1: -4.1,
    },
  );
});

test('invalid numeric fields are ignored without discarding valid fields', () => {
  assert.deepEqual(
    parseFirmwareLine('STATUS READY X=bad Y=10.3 J1=-4.1 FAULT=0'),
    { kind: 'status', state: 'READY', y: 10.3, j1: -4.1, fault: 0 },
  );
});

test('moving reached error and unknown stay distinct', () => {
  assert.equal(
    parseFirmwareLine('OK MOVING X=200 Y=80 J1=-18.4 J2=92.3').kind,
    'moving',
  );
  assert.deepEqual(parseFirmwareLine('OK REACHED'), { kind: 'reached' });
  assert.deepEqual(
    parseFirmwareLine('WARN SETTLED_WITH_ERROR'),
    { kind: 'settled-with-error' },
  );
  assert.deepEqual(
    parseFirmwareLine('ERR JOINT_LIMIT'),
    { kind: 'error', code: 'JOINT_LIMIT' },
  );
  assert.deepEqual(
    parseFirmwareLine('boot text'),
    { kind: 'unknown', raw: 'boot text' },
  );
});

test('PID parameter lines expose both loop gains and joint', () => {
  assert.deepEqual(
    parseFirmwareLine(
      'PID JOINT=SHOULDER SPEED_KP=10 SPEED_KI=9 POSITION_KP=50 POSITION_KI=5',
    ),
    {
      kind: 'pid',
      joint: 'SHOULDER',
      speedKp: 10,
      speedKi: 9,
      positionKp: 50,
      positionKi: 5,
    },
  );
});

test('magnet status exposes whether the coil driver is active', () => {
  assert.deepEqual(
    parseFirmwareLine('MAGNET STATUS ACTIVE=1'),
    { kind: 'magnet-status', active: true },
  );
  assert.deepEqual(
    parseFirmwareLine('MAGNET STATUS ACTIVE=0'),
    { kind: 'magnet-status', active: false },
  );
});

test('stepper lift status exposes bench-mode protection, homing, limits, and estimated pulses', () => {
  assert.deepEqual(
    parseFirmwareLine(
      'LIFT STATUS MOTION=UP ACTIVE=1 LIMITS=DISABLED REFERENCE=TOP ENDPOINT=UNKNOWN POSITION_STEPS=540 TARGET_STEPS=40000 RATE_HZ=8000 LOWER_LIMIT=0 UPPER_LIMIT=0 HEIGHT_MM=NA',
    ),
    {
      kind: 'lift-status',
      motion: 'UP',
      active: true,
      limitsEnabled: false,
      reference: 'TOP',
      endpoint: 'UNKNOWN',
      positionSteps: 540,
      targetSteps: 40000,
      rateHz: 8000,
      lowerLimitActive: false,
      upperLimitActive: false,
      heightMm: null,
    },
  );
});
