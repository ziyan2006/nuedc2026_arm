import test from 'node:test';
import assert from 'node:assert/strict';

import {
  CommandWriter,
  SerialSession,
} from '../../web/serial-session.mjs';

test('STATUS never queues twice', async () => {
  const writes = [];
  const writer = new CommandWriter(async (bytes) => {
    writes.push(new TextDecoder().decode(bytes));
  });

  assert.equal(writer.enqueue('STATUS', { dedupeKey: 'status' }), true);
  assert.equal(writer.enqueue('STATUS', { dedupeKey: 'status' }), false);
  await writer.whenIdle();
  assert.deepEqual(writes, ['STATUS\r\n']);
});

test('STOP removes pending normal commands', async () => {
  const writes = [];
  let releaseFirst;
  const firstWriteGate = new Promise((resolve) => {
    releaseFirst = resolve;
  });
  const writer = new CommandWriter(async (bytes) => {
    writes.push(new TextDecoder().decode(bytes));
    if (writes.length === 1) {
      await firstWriteGate;
    }
  });

  writer.enqueue('STATUS');
  writer.enqueue('GOTO 200.0 80.0');
  writer.enqueue('STOP', { priority: 'stop' });
  releaseFirst();
  await writer.whenIdle();
  assert.deepEqual(writes, ['STATUS\r\n', 'STOP\r\n']);
});

test('DISABLE remains behind an already queued STOP', async () => {
  const writes = [];
  let releaseFirst;
  const firstWriteGate = new Promise((resolve) => {
    releaseFirst = resolve;
  });
  const writer = new CommandWriter(async (bytes) => {
    writes.push(new TextDecoder().decode(bytes));
    if (writes.length === 1) {
      await firstWriteGate;
    }
  });

  writer.enqueue('STATUS');
  writer.enqueue('STOP', { priority: 'stop' });
  writer.enqueue('DISABLE', { priority: 'disable' });
  releaseFirst();
  await writer.whenIdle();
  assert.deepEqual(writes, ['STATUS\r\n', 'STOP\r\n', 'DISABLE\r\n']);
});

test('write failure is reported and clears pending work', async () => {
  const errors = [];
  const writer = new CommandWriter(
    async () => {
      throw new Error('write failed');
    },
    (error) => errors.push(error.message),
  );

  writer.enqueue('STATUS', { dedupeKey: 'status' });
  await writer.whenIdle();
  assert.deepEqual(errors, ['write failed']);
  assert.equal(writer.pendingKeys.size, 0);
  assert.equal(writer.queue.length, 0);
});

test('serial session opens, parses a line, writes, and closes a port', async () => {
  const writes = [];
  let inputController;
  const fakePort = {
    readable: new ReadableStream({
      start(controller) {
        inputController = controller;
      },
    }),
    writable: new WritableStream({
      write(bytes) {
        writes.push(new TextDecoder().decode(bytes));
      },
    }),
    async open(options) {
      this.openOptions = options;
    },
    async close() {
      this.closed = true;
    },
  };
  const session = new SerialSession();
  assert.equal(session.connected, false);
  const lineReceived = new Promise((resolve) => {
    session.addEventListener('line', (event) => resolve(event.detail), { once: true });
  });

  await session.connect(fakePort);
  assert.equal(session.connected, true);
  assert.equal(fakePort.openOptions.baudRate, 115200);
  session.send('STATUS');
  await session.whenIdle();
  inputController.enqueue(new TextEncoder().encode('STATUS READY X=1 Y=2 J1=3 J2=4 FAULT=0\r\n'));
  const detail = await lineReceived;
  assert.equal(detail.event.kind, 'status');
  assert.equal(detail.event.state, 'READY');
  assert.deepEqual(writes, ['STATUS\r\n']);

  await session.disconnect();
  assert.equal(session.connected, false);
  assert.equal(fakePort.closed, true);
});
