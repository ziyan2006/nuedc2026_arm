const NUMBER_FIELDS = new Set(['X', 'Y', 'J1', 'J2', 'FAULT']);

export class LineDecoder {
  constructor() {
    this.buffer = '';
    this.skipLeadingLf = false;
  }

  push(text) {
    let chunk = String(text);
    if (this.skipLeadingLf && chunk.startsWith('\n')) {
      chunk = chunk.slice(1);
    }
    this.skipLeadingLf = false;
    this.buffer += chunk;
    const lines = [];

    while (true) {
      const indexes = [
        this.buffer.indexOf('\r'),
        this.buffer.indexOf('\n'),
      ].filter((index) => index >= 0);

      if (indexes.length === 0) {
        break;
      }

      const index = Math.min(...indexes);
      const ending = this.buffer[index];
      const line = this.buffer.slice(0, index).trim();
      this.buffer = this.buffer.slice(index + 1);

      if (ending === '\r') {
        if (this.buffer.startsWith('\n')) {
          this.buffer = this.buffer.slice(1);
        }
        else if (this.buffer.length === 0) {
          this.skipLeadingLf = true;
        }
      }

      if (line) {
        lines.push(line);
      }
    }

    return lines;
  }
}

function parseFields(tokens) {
  const fields = {};

  for (const token of tokens) {
    const [name, rawValue] = token.split('=', 2);
    if (!NUMBER_FIELDS.has(name) || rawValue === undefined) {
      continue;
    }

    const value = Number(rawValue);
    if (Number.isFinite(value)) {
      fields[name.toLowerCase()] = value;
    }
  }

  return fields;
}

export function parseFirmwareLine(line) {
  const normalized = line.trim();
  const tokens = normalized.split(/\s+/);

  if (tokens[0] === 'STATUS' && tokens.length >= 2) {
    const values = Object.fromEntries(
      tokens.slice(2).map((token) => token.split('=', 2)),
    );
    return {
      kind: 'status',
      state: tokens[1],
      ...(values.CALIBRATION ? { calibration: values.CALIBRATION } : {}),
      ...parseFields(tokens.slice(2)),
    };
  }

  if (tokens[0] === 'LIFT' && tokens[1] === 'STATUS') {
    const values = Object.fromEntries(
      tokens.slice(2).map((token) => token.split('=', 2)),
    );
    const positionSteps = Number(values.POSITION_STEPS);
    const targetSteps = Number(values.TARGET_STEPS);
    const rateHz = Number(values.RATE_HZ);
    const heightMm = Number(values.HEIGHT_MM);
    return {
      kind: 'lift-status',
        motion: values.MOTION ?? 'UNKNOWN',
        active: values.ACTIVE === '1',
        limitsEnabled: values.LIMITS !== 'DISABLED',
        reference: values.REFERENCE ?? (values.HOMED === '1' ? 'BOTTOM' : 'NONE'),
        endpoint: values.ENDPOINT ?? 'UNKNOWN',
        positionSteps: Number.isFinite(positionSteps) ? positionSteps : null,
        targetSteps: Number.isFinite(targetSteps) ? targetSteps : null,
        rateHz: Number.isFinite(rateHz) ? rateHz : null,
      lowerLimitActive: values.LOWER_LIMIT === '1',
      upperLimitActive: values.UPPER_LIMIT === '1',
      heightMm: Number.isFinite(heightMm) ? heightMm : null,
    };
  }

  if (tokens[0] === 'MAGNET' && tokens[1] === 'STATUS') {
    const values = Object.fromEntries(
      tokens.slice(2).map((token) => token.split('=', 2)),
    );
    return { kind: 'magnet-status', active: values.ACTIVE === '1' };
  }

  if (tokens[0] === 'WRIST' && tokens[1] === 'STATUS') {
    const values = Object.fromEntries(
      tokens.slice(2).map((token) => token.split('=', 2)),
    );
    const angle = Number(values.ANGLE);
    const pulseUs = Number(values.PULSE_US);
    if (Number.isFinite(angle) && Number.isFinite(pulseUs)) {
      return {
        kind: 'wrist-status',
        angle,
        pulseUs,
        holding: values.HOLDING === '1',
      };
    }
  }

  if (tokens[0] === 'PAPER' && tokens[1] === 'STATUS') {
    const values = Object.fromEntries(
      tokens.slice(2).map((token) => token.split('=', 2)),
    );
    const number = (name) => Number(values[name]);
    const numericValues = [
      'MASK', 'SCALE', 'ROTATION', 'RMS', 'MAX_ERROR',
      'LB_X', 'LB_Y', 'RB_X', 'RB_Y', 'RT_X', 'RT_Y', 'LT_X', 'LT_Y',
    ].map(number);
    if (values.STATE && numericValues.every(Number.isFinite)) {
      return {
        kind: 'paper-status',
        state: values.STATE,
        mask: number('MASK'),
        scale: number('SCALE'),
        rotation: number('ROTATION'),
        rms: number('RMS'),
        maxError: number('MAX_ERROR'),
        corners: {
          LB: { x: number('LB_X'), y: number('LB_Y') },
          RB: { x: number('RB_X'), y: number('RB_Y') },
          RT: { x: number('RT_X'), y: number('RT_Y') },
          LT: { x: number('LT_X'), y: number('LT_Y') },
        },
      };
    }
  }

  if (tokens[0] === 'PAPER' && tokens[1] === 'CORNER') {
    const values = Object.fromEntries(
      tokens.slice(2).map((token) => token.split('=', 2)),
    );
    const x = Number(values.ARM_X);
    const y = Number(values.ARM_Y);
    if (['LB', 'RB', 'RT', 'LT'].includes(values.NAME)
        && Number.isFinite(x) && Number.isFinite(y)) {
      return { kind: 'paper-corner', name: values.NAME, x, y };
    }
  }

  if (tokens[0] === 'PAPER' && tokens[1] === 'FIT') {
    const values = Object.fromEntries(
      tokens.slice(2).map((token) => token.split('=', 2)),
    );
    const scale = Number(values.SCALE);
    const rotation = Number(values.ROTATION);
    const rms = Number(values.RMS);
    const maxError = Number(values.MAX_ERROR);
    if ([scale, rotation, rms, maxError].every(Number.isFinite)) {
      return { kind: 'paper-fit', scale, rotation, rms, maxError };
    }
  }

  if (tokens[0] === 'MOTOR' && tokens[1] === 'STATUS') {
    const values = Object.fromEntries(
      tokens.slice(2).map((token) => token.split('=', 2)),
    );
    const shoulderAngle = Number(values.S_ANGLE);
    const shoulderError = Number(values.S_ERR);
    const elbowAngle = Number(values.E_ANGLE);
    const elbowError = Number(values.E_ERR);
    if (
      values.S_TYPE
      && values.S_BUS
      && values.E_TYPE
      && values.E_BUS
      && [shoulderAngle, shoulderError, elbowAngle, elbowError].every(Number.isFinite)
    ) {
      return {
        kind: 'motor-status',
        shoulder: {
          type: values.S_TYPE,
          bus: values.S_BUS,
          online: values.S_ONLINE === '1',
          angle: shoulderAngle,
          error: shoulderError,
        },
        elbow: {
          type: values.E_TYPE,
          bus: values.E_BUS,
          online: values.E_ONLINE === '1',
          angle: elbowAngle,
          error: elbowError,
        },
      };
    }
  }

  if (tokens[0] === 'RMD' && tokens[1] === 'PID') {
    const values = Object.fromEntries(
      tokens.slice(2).map((token) => token.split('=', 2)),
    );
    const angleKp = Number(values.ANGLE_KP);
    const angleKi = Number(values.ANGLE_KI);
    const speedKp = Number(values.SPEED_KP);
    const speedKi = Number(values.SPEED_KI);
    const iqKp = Number(values.IQ_KP);
    const iqKi = Number(values.IQ_KI);
    if ([angleKp, angleKi, speedKp, speedKi, iqKp, iqKi].every(Number.isFinite)) {
      return {
        kind: 'rmd-pid',
        angleKp,
        angleKi,
        speedKp,
        speedKi,
        iqKp,
        iqKi,
      };
    }
  }

  if (tokens[0] === 'ELBOW' && tokens[1] === 'PID') {
    const values = Object.fromEntries(
      tokens.slice(2).map((token) => token.split('=', 2)),
    );
    const kp = Number(values.KP);
    const ki = Number(values.KI);
    const kd = Number(values.KD);
    if (['POSITION', 'SPEED', 'CURRENT'].includes(values.LOOP)
      && [kp, ki, kd].every(Number.isFinite)) {
      return {
        kind: 'elbow-pid',
        loop: values.LOOP,
        kp,
        ki,
        kd,
      };
    }
  }

  if (tokens[0] === 'GRAVITY' && tokens[1] === 'STATUS') {
    const values = Object.fromEntries(
      tokens.slice(2).map((token) => token.split('=', 2)),
    );
    const link1GainDeg = Number(values.K1);
    const link2GainDeg = Number(values.K2);
    const maxBiasDeg = Number(values.MAX);
    const rampDegPerS = Number(values.RAMP);
    const sign = Number(values.SIGN);
    const biasDeg = Number(values.BIAS);
    if ([link1GainDeg, link2GainDeg, maxBiasDeg, rampDegPerS, sign, biasDeg]
      .every(Number.isFinite) && [-1, 1].includes(sign)) {
      return {
        kind: 'gravity-status',
        enabled: values.ENABLED === '1',
        link1GainDeg,
        link2GainDeg,
        maxBiasDeg,
        rampDegPerS,
        sign,
        biasDeg,
      };
    }
  }

  if (tokens[0] === 'OK' && tokens[1] === 'MOVING') {
    return {
      kind: 'moving',
      ...parseFields(tokens.slice(2)),
    };
  }

  if (tokens[0] === 'PID') {
    const values = Object.fromEntries(
      tokens.slice(1).map((token) => token.split('=', 2)),
    );
    const speedKp = Number(values.SPEED_KP);
    const speedKi = Number(values.SPEED_KI);
    const positionKp = Number(values.POSITION_KP);
    const positionKi = Number(values.POSITION_KI);
    if (
      ['SHOULDER', 'ELBOW'].includes(values.JOINT)
      && [speedKp, speedKi, positionKp, positionKi].every(Number.isFinite)
    ) {
      return {
        kind: 'pid',
        joint: values.JOINT,
        speedKp,
        speedKi,
        positionKp,
        positionKi,
      };
    }
  }

  if (normalized === 'OK REACHED') {
    return { kind: 'reached' };
  }

  if (normalized === 'WARN SETTLED_WITH_ERROR') {
    return { kind: 'settled-with-error' };
  }

  if (tokens[0] === 'OK') {
    return { kind: 'ok', message: tokens.slice(1).join(' ') };
  }

  if (tokens[0] === 'ERR') {
    return { kind: 'error', code: tokens.slice(1).join(' ') };
  }

  return { kind: 'unknown', raw: normalized };
}
