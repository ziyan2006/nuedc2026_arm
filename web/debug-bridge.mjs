export class DebugBridge {
  constructor({
    fetchImpl = globalThis.fetch.bind(globalThis),
    setTimeoutImpl = globalThis.setTimeout.bind(globalThis),
    clearTimeoutImpl = globalThis.clearTimeout.bind(globalThis),
    randomUUID = () => globalThis.crypto.randomUUID(),
  } = {}) {
    this.fetchImpl = fetchImpl;
    this.setTimeoutImpl = setTimeoutImpl;
    this.clearTimeoutImpl = clearTimeoutImpl;
    this.randomUUID = randomUUID;
    this.token = null;
    this.clientId = null;
    this.heartbeatMs = 1000;
    this.pollMs = 200;
    this.heartbeatTimer = null;
    this.pollTimer = null;
    this.running = false;
    this.lastError = null;
    this.sendCommand = () => false;
    this.getState = () => ({});
    this.isSerialConnected = () => false;
  }

  async start({ sendCommand, getState, isSerialConnected }) {
    this.sendCommand = sendCommand;
    this.getState = getState;
    this.isSerialConnected = isSerialConnected;
    try {
      const response = await this.fetchImpl('/__debug/bootstrap');
      if (!response.ok) {
        throw new Error(`Debug bootstrap failed with HTTP ${response.status}`);
      }
      const bootstrap = await response.json();
      this.token = bootstrap.token;
      this.heartbeatMs = Number.isFinite(bootstrap.heartbeatMs)
        ? bootstrap.heartbeatMs
        : 1000;
      this.pollMs = Number.isFinite(bootstrap.pollMs) ? bootstrap.pollMs : 200;
      this.clientId = `page-${this.randomUUID()}`;
      this.running = true;
      this.scheduleHeartbeat();
      this.schedulePoll();
      return true;
    }
    catch (error) {
      this.recordError(error);
      this.running = false;
      return false;
    }
  }

  stop() {
    this.running = false;
    if (this.heartbeatTimer !== null) {
      this.clearTimeoutImpl(this.heartbeatTimer);
      this.heartbeatTimer = null;
    }
    if (this.pollTimer !== null) {
      this.clearTimeoutImpl(this.pollTimer);
      this.pollTimer = null;
    }
  }

  async runHeartbeatOnce() {
    if (!this.token || !this.clientId) return false;
    try {
      const state = this.getState() ?? {};
      const response = await this.request('/__debug/heartbeat', {
        method: 'POST',
        body: JSON.stringify({
          clientId: this.clientId,
          serialConnected: Boolean(this.isSerialConnected()),
          controllerState: state.controllerState ?? 'UNKNOWN',
          fault: Number.isFinite(state.fault) ? state.fault : 0,
        }),
      });
      if (!response.ok) {
        throw new Error(`Debug heartbeat failed with HTTP ${response.status}`);
      }
      return true;
    }
    catch (error) {
      this.recordError(error);
      return false;
    }
  }

  async pollOnce() {
    if (!this.token || !this.clientId || !this.isSerialConnected()) return null;
    try {
      const response = await this.request(
        `/__debug/next?clientId=${encodeURIComponent(this.clientId)}`,
        { method: 'GET' },
      );
      if (response.status === 204) return null;
      if (!response.ok) {
        throw new Error(`Debug command poll failed with HTTP ${response.status}`);
      }
      const item = await response.json();
      if (!item?.command) return null;
      let accepted = false;
      try {
        accepted = Boolean(this.sendCommand(item.command));
      }
      catch (error) {
        this.recordError(error);
      }
      await this.postEvent({
        type: accepted ? 'command-dispatched' : 'command-rejected',
        commandId: item.id,
        command: item.command,
      });
      return accepted;
    }
    catch (error) {
      this.recordError(error);
      return null;
    }
  }

  async publishLine(detail, state = {}) {
    return this.postEvent({
      type: 'serial-line',
      line: detail?.line ?? String(detail ?? ''),
      event: detail?.event ?? null,
      controllerState: state?.controllerState ?? 'UNKNOWN',
      fault: Number.isFinite(state?.fault) ? state.fault : 0,
    });
  }

  async publishError(error, state = {}) {
    return this.postEvent({
      type: 'serial-error',
      message: error?.message ?? String(error ?? 'Unknown serial error'),
      controllerState: state?.controllerState ?? 'UNKNOWN',
      fault: Number.isFinite(state?.fault) ? state.fault : 0,
    });
  }

  async publishConnection(connected, state = {}) {
    return this.postEvent({
      type: connected ? 'serial-connected' : 'serial-disconnected',
      serialConnected: Boolean(connected),
      controllerState: state?.controllerState ?? 'UNKNOWN',
      fault: Number.isFinite(state?.fault) ? state.fault : 0,
    });
  }

  scheduleHeartbeat() {
    if (!this.running) return;
    this.heartbeatTimer = this.setTimeoutImpl(async () => {
      this.heartbeatTimer = null;
      await this.runHeartbeatOnce();
      this.scheduleHeartbeat();
    }, this.heartbeatMs);
  }

  schedulePoll() {
    if (!this.running) return;
    this.pollTimer = this.setTimeoutImpl(async () => {
      this.pollTimer = null;
      await this.pollOnce();
      this.schedulePoll();
    }, this.pollMs);
  }

  async request(path, options = {}) {
    return this.fetchImpl(path, {
      ...options,
      headers: {
        ...(options.headers ?? {}),
        'X-Arm-Debug-Token': this.token,
        'Content-Type': 'application/json',
      },
    });
  }

  async postEvent(event) {
    try {
      const response = await this.request('/__debug/event', {
        method: 'POST',
        body: JSON.stringify(event),
      });
      if (!response.ok) {
        throw new Error(`Debug event publish failed with HTTP ${response.status}`);
      }
      return true;
    }
    catch (error) {
      this.recordError(error);
      return false;
    }
  }

  recordError(error) {
    this.lastError = error instanceof Error ? error : new Error(String(error));
  }
}
