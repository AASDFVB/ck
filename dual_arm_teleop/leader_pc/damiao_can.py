"""
达妙 USB-CAN（DM-USBCU1，VID:PID=2e88:4603，枚举为 /dev/ttyACMx）驱动。
协议实现参考 python-can-damiao（gaoyichuan/python-can-damiao）并据实机抓帧修正：

- 串口波特率 2Mbps
- 设 CAN 速率：55 05 <index> AA 55（1Mbps → index 0）
- 发送帧（30B）：55 AA | 1E | 03 | 次数 u32LE | 间隔 u32LE(100us) | 帧类型 u8 |
  CAN ID u32LE | 数据/远程 u8 | DLC u8 | idAcc u8 | dataAcc u8 | data[8] | CRC8
- 接收帧（16B）：AA | cmd(0x11=收) | info(dlc 等) | CAN ID **u32LE** | data[8] | 55
  （实测本适配器 CAN ID 为小端；插件的 ">I" 与本机固件不符）
- CRC8：poly=0x8C，init=0x00，LSB 先行，覆盖整帧（CRC 占位 0）
"""
import serial
import struct
import time


def _crc8(data) -> int:
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8C if crc & 1 else crc >> 1
    return crc


# 速率索引（1Mbps = 0）
_BAUD_INDEX = {1000000: 0, 500000: 3, 250000: 5, 125000: 7}


class DamiaoCanBus:
    """接口与 socketcan_raw.CanBus 对齐：send(id, data8) / recv(ms) -> (id, data)"""

    def __init__(self, port: str, bitrate: int = 1000000,
                 baudrate: int = 2000000):
        if bitrate not in _BAUD_INDEX:
            raise ValueError(f"不支持的 CAN 速率: {bitrate}")
        self.ser = serial.Serial(port, baudrate, timeout=0.1)
        self._set_bitrate(bitrate)
        self._rbuf = bytearray()

    def _set_bitrate(self, bitrate: int):
        self.ser.write(bytes([0x55, 0x05, _BAUD_INDEX[bitrate], 0xAA, 0x55]))
        time.sleep(0.2)
        self.ser.read_all()

    def send(self, can_id: int, data: bytes):
        assert len(data) == 8
        f = bytearray(bytes([0x55, 0xAA, 30, 0x03]))
        f += struct.pack('<I', 1)      # 发送次数
        f += struct.pack('<I', 10)     # 间隔（100us 单位）
        f.append(0)                    # 标准帧
        f += struct.pack('<I', can_id & 0x7FF)
        f.append(0)                    # 数据帧
        f.append(8)                    # DLC
        f.append(0)                    # idAcc
        f.append(0)                    # dataAcc
        f += data
        f.append(0)                    # CRC 占位
        f[-1] = _crc8(f)
        self.ser.write(f)

    def recv(self, timeout_ms: float = 10.0) -> tuple | None:
        """返回 (can_id, data8) 或 None"""
        self.ser.timeout = timeout_ms / 1000.0
        self._rbuf += self.ser.read(256)
        buf = self._rbuf
        # 找 16 字节帧：AA xx xx .... 55
        for i in range(0, len(buf) - 15):
            if buf[i] == 0xAA and buf[i + 15] == 0x55 and buf[i + 1] == 0x11:
                cmd = buf[i + 1]
                info = buf[i + 2]
                can_id = struct.unpack('<I', buf[i + 3:i + 7])[0] & 0x7FF
                data = bytes(buf[i + 7:i + 15])
                self._rbuf = buf[i + 16:]
                if cmd == 0x11:  # 接收成功帧
                    return can_id, data
                continue
        # 保留末尾可能的半帧
        if len(buf) > 32:
            self._rbuf = buf[-16:]
        return None

    def close(self):
        try:
            self.ser.close()
        except OSError:
            pass
