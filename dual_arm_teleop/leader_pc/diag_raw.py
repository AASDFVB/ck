#!/usr/bin/env python3
"""直接读 j1 原始反馈帧 POS 字节 + 解码，判断减速比关系。"""
import sys, time, math
sys.path.insert(0, '.')
import damiao_can, dm_mit
from leader_teleop import find_usb_serial

port = find_usb_serial(0x2E88, 0x4603)
if port is None:
    print("❌ 无适配器"); sys.exit(1)
bus = damiao_can.DamiaoCanBus(port, 1_000_000)

print("读 j1 原始反馈帧（转动 j1 到物理90°，看POS，Ctrl+C退出）")
print(f"{'POS原始':>8} {'q(P12.57)rad':>13} {'q角度°':>9} {'/40角度°':>10}")
try:
    while True:
        bus.send(2, dm_mit.ENABLE_FRAME)
        r = bus.recv(timeout_ms=5)
        if r:
            cid, data = r
            if cid == 0x12:
                p_u = (data[1] << 8) | data[2]
                q = dm_mit._scale_from_uint(p_u, -12.5664, 12.5664, 16)
                print(f"{p_u:>8} {q:>+13.4f} {math.degrees(q):>+9.2f} "
                      f"{math.degrees(q/40):>+10.2f}")
except KeyboardInterrupt:
    pass
finally:
    bus.close()
