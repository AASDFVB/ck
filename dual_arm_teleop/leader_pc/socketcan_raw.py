"""
纯标准库的 SocketCAN（CAN_RAW）封装，无需安装 python-can。
用法：接口先由 slcand 建立（见 README）：
    sudo slcand -o -c -s6 /dev/ttyUSBx slcan0
    sudo ip link set up slcan0
"""
import socket
import struct
import time

CAN_EFF_FLAG = 0x80000000
CAN_RTR_FLAG = 0x40000000
CAN_ERR_FLAG = 0x20000000
CAN_SFF_MASK = 0x000007FF

# Linux can_frame：u32 id + u8 dlc + 3 pad + 8 data = 16 字节
_CAN_FRAME_FMT = "=IB3x8s"
_CAN_FRAME_SIZE = struct.calcsize(_CAN_FRAME_FMT)


class CanError(Exception):
    pass


class CanBus:
    def __init__(self, ifname: str):
        self.ifname = ifname
        self.sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            self.sock.bind((ifname,))
        except OSError as e:
            raise CanError(f"绑定 {ifname} 失败（先运行 slcand 并 ip link set up）：{e}") from e

    def send(self, can_id: int, data: bytes):
        """发送标准帧（id ≤ 0x7FF）"""
        assert len(data) <= 8
        frame = struct.pack(_CAN_FRAME_FMT, can_id & CAN_SFF_MASK, len(data),
                            data.ljust(8, b'\x00'))
        self.sock.send(frame)

    def recv(self, timeout_ms: float = 10.0) -> tuple | None:
        """返回 (can_id, data) 或 None（超时）"""
        self.sock.settimeout(timeout_ms / 1000.0)
        try:
            frame = self.sock.recv(_CAN_FRAME_SIZE)
        except socket.timeout:
            return None
        if len(frame) < _CAN_FRAME_SIZE:
            return None
        can_id, dlc, data = struct.unpack(_CAN_FRAME_FMT, frame)
        return can_id & CAN_SFF_MASK, data[:dlc]

    def close(self):
        try:
            self.sock.close()
        except OSError:
            pass

    @staticmethod
    def wait_for_traffic(ifname: str, timeout_s: float = 1.0):
        """上电自检：CAN 总线上是否收到任何帧"""
        bus = CanBus(ifname)
        t0 = time.time()
        n = 0
        while time.time() - t0 < timeout_s:
            r = bus.recv(timeout_ms=100)
            if r is not None:
                n += 1
        bus.close()
        return n
