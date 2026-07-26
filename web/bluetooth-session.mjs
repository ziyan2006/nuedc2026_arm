import { CommandWriter } from './serial-session.mjs';
import { LineDecoder, parseFirmwareLine } from './serial-protocol.mjs';

export const DX_BT24_SERVICE_UUID = '0000ffe0-0000-1000-8000-00805f9b34fb';

function characteristicCanWrite(characteristic) {
  return characteristic.properties.writeWithoutResponse || characteristic.properties.write;
}

function characteristicCanNotify(characteristic) {
  return characteristic.properties.notify || characteristic.properties.indicate;
}

export class BluetoothSession extends EventTarget {
  constructor({ bluetooth = globalThis.navigator?.bluetooth } = {}) {
    super();
    this.bluetooth = bluetooth;
    this.device = null;
    this.writerCharacteristic = null;
    this.notificationCharacteristic = null;
    this.commands = null;
    this.disconnectTask = null;
    this.textDecoder = new TextDecoder();
    this.lines = new LineDecoder();
    this.onCharacteristicValueChanged = this.onCharacteristicValueChanged.bind(this);
    this.onGattDisconnected = this.onGattDisconnected.bind(this);
  }

  get connected() {
    return this.device?.gatt?.connected === true;
  }

  async connect() {
    if (this.device) {
      throw new Error('Bluetooth device is already selected');
    }
    if (!this.bluetooth?.requestDevice) {
      throw new Error('当前浏览器不支持 Web Bluetooth，请使用桌面版 Chrome 或 Edge');
    }

    try {
      this.device = await this.bluetooth.requestDevice({
        filters: [{ services: [DX_BT24_SERVICE_UUID] }],
      });
      this.device.addEventListener('gattserverdisconnected', this.onGattDisconnected);
      const server = await this.device.gatt.connect();
      const service = await server.getPrimaryService(DX_BT24_SERVICE_UUID);
      const characteristics = await service.getCharacteristics();
      this.writerCharacteristic = characteristics.find(characteristicCanWrite) ?? null;
      this.notificationCharacteristic = characteristics.find(characteristicCanNotify) ?? null;

      if (!this.writerCharacteristic || !this.notificationCharacteristic) {
        throw new Error('BT24 未提供可写和可通知的串口特征');
      }

      this.notificationCharacteristic.addEventListener(
        'characteristicvaluechanged',
        this.onCharacteristicValueChanged,
      );
      await this.notificationCharacteristic.startNotifications();
      this.commands = new CommandWriter(
        (bytes) => this.writeBytes(bytes),
        (error) => this.dispatchError(error),
      );
    }
    catch (error) {
      await this.reset(true);
      throw error;
    }
  }

  dispatchError(error) {
    this.dispatchEvent(new CustomEvent('error', { detail: error }));
  }

  onCharacteristicValueChanged(event) {
    const value = event.target.value;
    if (!value) return;
    const bytes = new Uint8Array(value.buffer, value.byteOffset, value.byteLength);
    const text = this.textDecoder.decode(bytes, { stream: true });
    for (const line of this.lines.push(text)) {
      this.dispatchEvent(new CustomEvent('line', {
        detail: { line, event: parseFirmwareLine(line) },
      }));
    }
  }

  async writeBytes(bytes) {
    if (!this.writerCharacteristic) {
      throw new Error('蓝牙写特征不可用');
    }
    if (this.writerCharacteristic.properties.writeWithoutResponse) {
      await this.writerCharacteristic.writeValueWithoutResponse(bytes);
      return;
    }
    await this.writerCharacteristic.writeValue(bytes);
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

  onGattDisconnected() {
    if (this.device) {
      this.dispatchError(new Error('蓝牙设备已断开连接'));
    }
  }

  async disconnect() {
    if (!this.device) {
      return;
    }
    if (this.disconnectTask) {
      return this.disconnectTask;
    }

    this.disconnectTask = this.reset(true);
    try {
      await this.disconnectTask;
    }
    finally {
      this.disconnectTask = null;
    }
  }

  async reset(disconnectGatt) {
    await this.commands?.whenIdle();
    await this.notificationCharacteristic?.stopNotifications().catch(() => {});
    this.notificationCharacteristic?.removeEventListener(
      'characteristicvaluechanged',
      this.onCharacteristicValueChanged,
    );
    this.device?.removeEventListener('gattserverdisconnected', this.onGattDisconnected);
    if (disconnectGatt && this.device?.gatt?.connected) {
      this.device.gatt.disconnect();
    }
    this.device = null;
    this.writerCharacteristic = null;
    this.notificationCharacteristic = null;
    this.commands = null;
    this.textDecoder = new TextDecoder();
    this.lines = new LineDecoder();
  }
}
