"""
C 板二进制协议（PC 端，对应固件 serial_protocol.c 与 docs/02）。
帧：SOF(0xAA) CMD SEQ LEN PAYLOAD CRC16(LE)
CRC16-CCITT-FALSE：poly=0x1021 init=0xFFFF，覆盖 CMD..PAYLOAD。
"""
import struct

SOF = 0xAA
FRAME_OVERHEAD = 6  # SOF+CMD+SEQ+LEN+CRC16(2)
MAX_PAYLOAD = 120

# PC → C 板
CMD_SET_TARGET = 0x01
CMD_ENABLE = 0x02
CMD_DISABLE = 0x03
CMD_SET_GAINS = 0x04
CMD_SET_ZERO = 0x05
CMD_ESTOP = 0x06
CMD_RESET_STOP = 0x07
CMD_GET_STATUS = 0x08
CMD_SET_OFFSETS = 0x09

# C 板 → PC
RSP_STATUS = 0x81
RSP_ACK = 0x82
RSP_NACK = 0x83
RSP_INFO = 0x84

# 错误码
SP_OK = 0
SP_ERR_BAD_LEN = 1
SP_ERR_BAD_PAYLOAD = 2
SP_ERR_UNKNOWN_CMD = 3
SP_ERR_STATE = 4

# 状态机
ARM_DISABLED = 0
ARM_HOLD = 1
ARM_TRACKING = 2
ARM_STOPPED = 3
ARM_FAULT = 4

STOP_NONE = 0
STOP_ESTOP = 1
STOP_TARGET_WATCHDOG = 2
STOP_COMM_WATCHDOG = 3
STOP_MOTOR_FAULT = 4
STOP_LIMIT = 5


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def build_frame(cmd: int, seq: int, payload: bytes = b'') -> bytes:
    assert len(payload) <= MAX_PAYLOAD
    body = bytes([cmd, seq, len(payload)]) + payload
    return bytes([SOF]) + body + struct.pack('<H', crc16(body))


class StreamParser:
    """字节流解析：与固件 sp_parser 相同的状态机"""

    def __init__(self):
        self.reset()

    def reset(self):
        self.buf = bytearray()
        self.state = 0  # 0 找SOF 1 收头 2 收载荷+CRC
        self.expect = 0
        self.crc_ok = 0
        self.crc_bad = 0

    def feed(self, byte: int):
        """喂入一个字节，返回完整帧的 (cmd, seq, payload) 或 None"""
        if self.state == 0:
            if byte == SOF:
                self.buf = bytearray([byte])
                self.state = 1
            return None
        self.buf.append(byte)
        if self.state == 1:
            if len(self.buf) == 4:
                plen = self.buf[3]
                if plen > MAX_PAYLOAD:
                    self.state = 0
                    return None
                self.expect = FRAME_OVERHEAD + plen
                self.state = 2
            return None
        # state 2
        if len(self.buf) == self.expect:
            self.state = 0
            crc_rx = self.buf[-2] | (self.buf[-1] << 8)
            if crc_rx == crc16(self.buf[1:-2]):
                self.crc_ok += 1
                return self.buf[1], self.buf[2], bytes(self.buf[4:-2])
            self.crc_bad += 1
        return None


# ---- 载荷编解码 ----

def pack_set_target(flags: int, q: list) -> bytes:
    return bytes([flags & 0xFF]) + struct.pack('<7f', *q)


def pack_mask(mask: int) -> bytes:
    return bytes([mask & 0x7F])


def pack_set_gains(kp: list, kd: list) -> bytes:
    out = b''
    for i in range(7):
        out += struct.pack('<ff', kp[i], kd[i])
    return out


def pack_set_offsets(offsets: list) -> bytes:
    return struct.pack('<7f', *offsets)


def parse_status(payload: bytes) -> dict:
    """解析 STATUS 载荷（66 字节基础 + 可选 16 字节 CAN 诊断）→ 关节数据字典"""
    if len(payload) < 66:
        return None
    joints = []
    for i in range(7):
        o = 3 + i * 9
        pos = struct.unpack('<i', payload[o:o + 4])[0] * 1e-6
        vel = struct.unpack('<h', payload[o + 4:o + 6])[0] * 0.01
        tau = struct.unpack('<h', payload[o + 6:o + 8])[0] * 0.01
        temp = payload[o + 8] if payload[o + 8] < 128 else payload[o + 8] - 256
        joints.append({'pos': pos, 'vel': vel, 'tau': tau, 'temp': temp})
    result = {
        'state': payload[0],
        'stop_reason': payload[1],
        'flags': payload[2],
        'joints': joints,
    }
    if len(payload) >= 96:
        fb_age = [struct.unpack('<H', payload[66 + i * 2:68 + i * 2])[0]
                  for i in range(7)]
        result['fb_age'] = fb_age
    if len(payload) >= 82:
        can = {}
        for bi, name in ((0, 'can1'), (1, 'can2')):
            o = 80 + bi * 8
            esr = struct.unpack('<I', payload[o + 4:o + 8])[0]
            can[name] = {
                'rx_cnt': struct.unpack('<H', payload[o:o + 2])[0],
                'tx_drop': struct.unpack('<H', payload[o + 2:o + 4])[0],
                'esr': esr,
                'tec': (esr >> 16) & 0xFF,   # 发送错误计数
                'rec': (esr >> 24) & 0xFF,   # 接收错误计数
                'lec': (esr >> 4) & 0x7,     # 最后错误码（3=ACK错 5=位错 6=填充错）
            }
        result['can'] = can
    return result
