import assert from 'node:assert/strict';
import test from 'node:test';
import { DebugBridge } from '../../web/debug-bridge.mjs';

function jsonResponse(value, status = 200) {
  return new Response(JSON.stringify(value), {
    status,
    headers: { 'Content-Type': 'application/json' },
  });
}

function makeBridgeWithNextCommand(command) {
  const postedEvents = [];
  const bridge = new DebugBridge({
    randomUUID: () => 'page-test',
    fetchImpl: async (url, options = {}) => {
      if (url.endsWith('/__debug/bootstrap')) {
        return jsonResponse({ token: 'token', heartbeatMs: 1000, pollMs: 200 });
      }
      if (url.includes('/__debug/next')) {
        return jsonResponse(command);
      }
      if (url.endsWith('/__debug/event')) {
        postedEvents.push(JSON.parse(options.body));
      }
      return jsonResponse({ status: 'ok' });
    },
    setTimeoutImpl: () => 1,
    clearTimeoutImpl: () => {},
  });
  bridge.postedEvents = postedEvents;
  return bridge;
}

test('disconnected page sends heartbeat but does not claim commands', async () => {
  const requests = [];
  const bridge = new DebugBridge({
    randomUUID: () => 'page-test',
    fetchImpl: async (url, options = {}) => {
      requests.push({ url, options });
      if (url.endsWith('/__debug/bootstrap')) {
        return jsonResponse({ token: 'token', heartbeatMs: 1000, pollMs: 200 });
      }
      return new Response(null, { status: 204 });
    },
    setTimeoutImpl: () => 1,
    clearTimeoutImpl: () => {},
  });

  await bridge.start({
    sendCommand: () => true,
    getState: () => ({ controllerState: 'DISABLED', fault: 0 }),
    isSerialConnected: () => false,
  });
  await bridge.runHeartbeatOnce();
  await bridge.pollOnce();

  assert.equal(requests.some(({ url }) => url.includes('/__debug/heartbeat')), true);
  assert.equal(requests.some(({ url }) => url.includes('/__debug/next')), false);
  bridge.stop();
});

test('connected page dispatches one command through injected sendCommand', async () => {
  const sent = [];
  const bridge = makeBridgeWithNextCommand({ id: 'cmd-000001', command: 'STATUS' });
  await bridge.start({
    sendCommand: (command) => { sent.push(command); return true; },
    getState: () => ({ controllerState: 'DISABLED', fault: 0 }),
    isSerialConnected: () => true,
  });
  await bridge.pollOnce();
  assert.deepEqual(sent, ['STATUS']);
  assert.equal(bridge.postedEvents.at(-1).type, 'command-dispatched');
  bridge.stop();
});

test('bridge reports rejected commands, lines, errors, and connection changes', async () => {
  const bridge = makeBridgeWithNextCommand({ id: 'cmd-000001', command: 'ENABLE' });
  await bridge.start({
    sendCommand: () => false,
    getState: () => ({ controllerState: 'READY', fault: 0 }),
    isSerialConnected: () => true,
  });
  await bridge.pollOnce();
  await bridge.publishLine({ line: 'STATUS READY FAULT=0', event: { kind: 'status' } }, { controllerState: 'READY', fault: 0 });
  await bridge.publishError(new Error('serial failed'), { controllerState: 'READY', fault: 1 });
  await bridge.publishConnection(true, { controllerState: 'READY', fault: 0 });
  await bridge.publishConnection(false, { controllerState: 'DISABLED', fault: 0 });

  assert.equal(bridge.postedEvents.some((event) => event.type === 'command-rejected'), true);
  assert.deepEqual(bridge.postedEvents.find((event) => event.type === 'serial-line').line, 'STATUS READY FAULT=0');
  assert.equal(bridge.postedEvents.find((event) => event.type === 'serial-error').message, 'serial failed');
  assert.equal(bridge.postedEvents.filter((event) => event.type === 'serial-connected').length, 1);
  assert.equal(bridge.postedEvents.filter((event) => event.type === 'serial-disconnected').length, 1);
  bridge.stop();
});

test('bridge swallows bootstrap and event request failures and stops timers', async () => {
  const timerIds = [];
  const clearedIds = [];
  const bridge = new DebugBridge({
    randomUUID: () => 'page-test',
    fetchImpl: async () => { throw new Error('offline'); },
    setTimeoutImpl: (callback) => { timerIds.push(callback); return timerIds.length; },
    clearTimeoutImpl: (id) => { clearedIds.push(id); },
  });
  const started = await bridge.start({
    sendCommand: () => true,
    getState: () => ({}),
    isSerialConnected: () => false,
  });
  assert.equal(started, false);
  assert.equal(bridge.lastError.message, 'offline');
  await bridge.publishError(new Error('event offline'), {});
  bridge.stop();
  assert.equal(clearedIds.length, 0);
});
