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

test('legacy PID parameter lines remain parseable for protocol compatibility', () => {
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

test('status parser exposes calibration state when firmware provides it', () => {
  assert.deepEqual(
    parseFirmwareLine('STATUS DISABLED CALIBRATION=SAVED J1=12.0 J2=-3.0 FAULT=0'),
    {
      kind: 'status',
      state: 'DISABLED',
      calibration: 'SAVED',
      j1: 12,
      j2: -3,
      fault: 0,
    },
  );
});

test('motor status exposes both joint buses, angles, and errors', () => {
  assert.deepEqual(
    parseFirmwareLine(
      'MOTOR STATUS S_TYPE=RMD-S-5005 S_BUS=RS485 S_ONLINE=1 S_ANGLE=12.3 S_ERR=0 E_TYPE=MS4005V3 E_BUS=CAN E_ONLINE=0 E_ANGLE=-4.5 E_ERR=7',
    ),
    {
      kind: 'motor-status',
      shoulder: {
        type: 'RMD-S-5005',
        bus: 'RS485',
        online: true,
        angle: 12.3,
        error: 0,
      },
      elbow: {
        type: 'MS4005V3',
        bus: 'CAN',
        online: false,
        angle: -4.5,
        error: 7,
      },
    },
  );
});

test('RMD PID status exposes all six tunable gains', () => {
  assert.deepEqual(
    parseFirmwareLine(
      'RMD PID ANGLE_KP=40 ANGLE_KI=0 SPEED_KP=20 SPEED_KI=5 IQ_KP=0 IQ_KI=0',
    ),
    {
      kind: 'rmd-pid',
      angleKp: 40,
      angleKi: 0,
      speedKp: 20,
      speedKi: 5,
      iqKp: 0,
      iqKi: 0,
    },
  );
});

test('MS4005 PID status exposes one elbow control loop', () => {
  assert.deepEqual(
    parseFirmwareLine('ELBOW PID LOOP=SPEED KP=300 KI=50 KD=5'),
    {
      kind: 'elbow-pid',
      loop: 'SPEED',
      kp: 300,
      ki: 50,
      kd: 5,
    },
  );
});

test('gravity status exposes applied bias and configuration', () => {
  assert.deepEqual(
    parseFirmwareLine(
      'GRAVITY STATUS ENABLED=1 K1=1.5 K2=0.8 MAX=4.0 RAMP=2.0 SIGN=-1 BIAS=-0.6',
    ),
    {
      kind: 'gravity-status',
      enabled: true,
      link1GainDeg: 1.5,
      link2GainDeg: 0.8,
      maxBiasDeg: 4,
      rampDegPerS: 2,
      sign: -1,
      biasDeg: -0.6,
    },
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

test('wrist status exposes command angle and pulse width', () => {
  assert.deepEqual(
    parseFirmwareLine('WRIST STATUS ANGLE=135.0 PULSE_US=1500 HOLDING=1'),
    {
      kind: 'wrist-status',
      angle: 135,
      pulseUs: 1500,
      holding: true,
    },
  );
});


test('paper calibration status exposes fit metrics and four arm corners', () => {
  assert.deepEqual(
    parseFirmwareLine(
      'PAPER STATUS STATE=SAVED MASK=15 SCALE=1.0 ROTATION=12.3 RMS=1.2 MAX_ERROR=2.4 LB_X=10.0 LB_Y=20.0 RB_X=300.0 RB_Y=80.0 RT_X=260.0 RT_Y=285.0 LT_X=-30.0 LT_Y=225.0',
    ),
    {
      kind: 'paper-status',
      state: 'SAVED',
      mask: 15,
      scale: 1,
      rotation: 12.3,
      rms: 1.2,
      maxError: 2.4,
      corners: {
        LB: { x: 10, y: 20 },
        RB: { x: 300, y: 80 },
        RT: { x: 260, y: 285 },
        LT: { x: -30, y: 225 },
      },
    },
  );
});

test('paper corner and fit replies remain distinct', () => {
  assert.deepEqual(
    parseFirmwareLine('PAPER CORNER NAME=RT ARM_X=123.4 ARM_Y=210.5'),
    { kind: 'paper-corner', name: 'RT', x: 123.4, y: 210.5 },
  );
  assert.deepEqual(
    parseFirmwareLine('PAPER FIT SCALE=1.0 ROTATION=-5.0 RMS=0.8 MAX_ERROR=1.4'),
    { kind: 'paper-fit', scale: 1, rotation: -5, rms: 0.8, maxError: 1.4 },
  );
});
