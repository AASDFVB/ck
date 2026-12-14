#!/usr/bin/env python3
"""只读 j1（can_id=18）POS，转臂看是否变化。"""
import sys, time
sys.path.insert(0,'.')
import damiao_can, dm_mit
from leader_teleop import find_usb_serial

bus = damiao_can.DamiaoCanBus(find_usb_serial(0x2E88, 0x4603), 1_000_000)

print("只读 j1（can_id=18）POS，转动 j1 看数字变不变，Ctrl+C 退出")
print(f"{'POS原始':>8} {'q(rad)':>9} {'角度°':>8}")
last = None
try:
    while True:
        bus.send(2, dm_mit.build_mit(0,0,0,0,0))  # 只发 j1
        r = bus.recv(timeout_ms=5)
        if r:
            cid, data = r
            if cid == 18:  # 0x12 = j1
                pos = (data[1]<<8) | data[2]
                q = dm_mit.parse_feedback(data)['q']
                if pos != last:
                    print(f"{pos:>8} {q:>+9.4f} {q*57.3:>+8.1f}")
                    last = pos
except KeyboardInterrupt:
    pass
finally:
    bus.close()
    print("[退出]")
