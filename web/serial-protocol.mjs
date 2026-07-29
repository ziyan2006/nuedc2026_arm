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
    return {
      kind: 'status',
      state: tokens[1],
      ...parseFields(tokens.slice(2)),
    };
  }

  if (tokens[0] === 'LIFT' && tokens[1] === 'STATUS') {
    const values = Object.fromEntries(
      tokens.slice(2).map((token) => token.split('=', 2)),
    );
    const pulseUs = Number(values.PULSE_US);
    const targetDeg = Number(values.TARGET_DEG);
    const heightMm = Number(values.HEIGHT_MM);
    return {
      kind: 'lift-status',
      motion: values.MOTION ?? 'UNKNOWN',
      active: values.ACTIVE === '1',
      pulseUs: Number.isFinite(pulseUs) ? pulseUs : null,
      targetDeg: Number.isFinite(targetDeg) ? targetDeg : null,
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
    const angleDeg = Number(values.ANGLE_DEG);
    const targetDeg = Number(values.TARGET_DEG);
    return {
      kind: 'wrist-status',
      state: values.STATE ?? 'UNKNOWN',
      angleDeg: Number.isFinite(angleDeg) ? angleDeg : null,
      targetDeg: Number.isFinite(targetDeg) ? targetDeg : null,
    };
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
