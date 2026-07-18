import { ARM_CONFIG } from './arm-config.mjs';
import { LineDecoder, parseFirmwareLine } from './serial-protocol.mjs';

export class CommandWriter {
  constructor(writeBytes, onError = () => {}) {
    this.writeBytes = writeBytes;
    this.onError = onError;
    this.queue = [];
    this.pendingKeys = new Set();
    this.running = false;
    this.idleResolvers = [];
  }

  enqueue(command, { priority = 'normal', dedupeKey = null } = {}) {
    if (dedupeKey && this.pendingKeys.has(dedupeKey)) {
      return false;
    }

    const item = { command, priority, dedupeKey };
    if (priority === 'stop') {
      this.queue = [item];
      this.pendingKeys.clear();
    }
    else if (priority === 'disable') {
      const insertionIndex = this.queue.findIndex(
        (queued) => queued.priority !== 'stop',
      );
      if (insertionIndex < 0) {
        this.queue.push(item);
      }
      else {
        this.queue.splice(insertionIndex, 0, item);
      }
    }
    else {
      this.queue.push(item);
    }

    if (dedupeKey) {
      this.pendingKeys.add(dedupeKey);
    }
    void this.drain();
    return true;
  }

  async drain() {
    if (this.running) {
      return;
    }

    this.running = true;
    try {
      while (this.queue.length > 0) {
        const item = this.queue.shift();
        await this.writeBytes(
          new TextEncoder().encode(`${item.command}\r\n`),
        );
        if (item.dedupeKey) {
          this.pendingKeys.delete(item.dedupeKey);
        }
      }
    }
    catch (error) {
      this.queue = [];
      this.pendingKeys.clear();
      this.onError(error);
    }
    finally {
      this.running = false;
      this.idleResolvers.splice(0).forEach((resolve) => resolve());
    }
  }

  whenIdle() {
    if (!this.running && this.queue.length === 0) {
      return Promise.resolve();
    }
    return new Promise((resolve) => this.idleResolvers.push(resolve));
  }
}

export class SerialSession extends EventTarget {
  constructor() {
    super();
    this.port = null;
    this.writer = null;
    this.reader = null;
    this.commands = null;
    this.abortController = null;
    this.readTask = null;
    this.disconnectTask = null;
  }

  get connected() {
    return this.port !== null;
  }

  async connect(port) {
    if (this.port) {
      throw new Error('Serial port is already open');
    }

    this.port = port;
    try {
      await port.open({
        baudRate: ARM_CONFIG.serial.baudRate,
        dataBits: 8,
        stopBits: 1,
        parity: 'none',
        flowControl: 'none',
      });
      this.writer = port.writable.getWriter();
      this.commands = new CommandWriter(
        (bytes) => this.writer.write(bytes),
        (error) => this.dispatchError(error),
      );
      this.abortController = new AbortController();
      this.readTask = this.readLoop().catch((error) => {
        if (!this.abortController.signal.aborted) {
          this.dispatchError(error);
        }
      });
    }
    catch (error) {
      this.port = null;
      throw error;
    }
  }

  dispatchError(error) {
    this.dispatchEvent(new CustomEvent('error', { detail: error }));
  }

  async readLoop() {
    this.reader = this.port.readable.getReader();
    const textDecoder = new TextDecoder();
    const lines = new LineDecoder();

    try {
      while (!this.abortController.signal.aborted) {
        const { value, done } = await this.reader.read();
        if (done) {
          break;
        }

        const text = textDecoder.decode(value, { stream: true });
        for (const line of lines.push(text)) {
          this.dispatchEvent(new CustomEvent('line', {
            detail: {
              line,
              event: parseFirmwareLine(line),
            },
          }));
        }
      }
    }
    finally {
      this.reader.releaseLock();
      this.reader = null;
    }
  }

  send(command, options) {
    if (!this.commands) {
      return false;
    }
    return this.commands.enqueue(command, options);
  }

  whenIdle() {
    return this.commands?.whenIdle() ?? Promise.resolve();
  }

  async disconnect() {
    if (!this.port) {
      return;
    }
    if (this.disconnectTask) {
      return this.disconnectTask;
    }

    this.disconnectTask = this.closePort();
    try {
      await this.disconnectTask;
    }
    finally {
      this.disconnectTask = null;
    }
  }

  async closePort() {
    this.abortController?.abort();
    await this.reader?.cancel().catch(() => {});
    await this.readTask?.catch(() => {});
    await this.commands?.whenIdle();
    this.writer?.releaseLock();
    await this.port.close();
    this.port = null;
    this.writer = null;
    this.commands = null;
    this.abortController = null;
    this.readTask = null;
  }
}
