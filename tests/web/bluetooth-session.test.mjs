import test from 'node:test';
import assert from 'node:assert/strict';

import { BluetoothSession } from '../../web/bluetooth-session.mjs';

function createCharacteristic({ write = false, notify = false } = {}) {
  const listeners = new Map();
  return {
    properties: { write, writeWithoutResponse: write, notify },
    writes: [],
    addEventListener(type, listener) {
      listeners.set(type, listener);
    },
    removeEventListener(type) {
      listeners.delete(type);
    },
    async startNotifications() {
      this.notificationsStarted = true;
      return this;
    },
    async stopNotifications() {
      this.notificationsStopped = true;
      return this;
    },
    async writeValueWithoutResponse(bytes) {
      this.writes.push(new TextDecoder().decode(bytes));
    },
    emit(text) {
      const bytes = new TextEncoder().encode(text);
      listeners.get('characteristicvaluechanged')?.({
        target: { value: new DataView(bytes.buffer) },
      });
    },
  };
}

test('bluetooth session selects DX-BT24 service, parses fragmented telemetry, writes, and disconnects', async () => {
  const writer = createCharacteristic({ write: true });
  const notifier = createCharacteristic({ notify: true });
  const service = {
    async getCharacteristics() {
      return [writer, notifier];
    },
  };
  const device = new EventTarget();
  device.name = 'DX-BT24';
  device.gatt = {
    connected: false,
    async connect() {
      this.connected = true;
      return {
        async getPrimaryService(uuid) {
          assert.equal(uuid, '0000ffe0-0000-1000-8000-00805f9b34fb');
          return service;
        },
      };
    },
    disconnect() {
      this.connected = false;
    },
  };
  const bluetooth = {
    async requestDevice(options) {
      assert.deepEqual(options.filters, [{ services: ['0000ffe0-0000-1000-8000-00805f9b34fb'] }]);
      return device;
    },
  };
  const session = new BluetoothSession({ bluetooth });
  const lineReceived = new Promise((resolve) => {
    session.addEventListener('line', (event) => resolve(event.detail), { once: true });
  });

  await session.connect();
  assert.equal(session.connected, true);
  assert.equal(notifier.notificationsStarted, true);

  session.send('STATUS');
  await session.whenIdle();
  assert.deepEqual(writer.writes, ['STATUS\r\n']);

  notifier.emit('STATUS READY X=1 Y=2 J1=3 J2=4 FAULT=0\r');
  notifier.emit('\n');
  const detail = await lineReceived;
  assert.equal(detail.event.kind, 'status');
  assert.equal(detail.event.state, 'READY');

  await session.disconnect();
  assert.equal(session.connected, false);
  assert.equal(notifier.notificationsStopped, true);
});
