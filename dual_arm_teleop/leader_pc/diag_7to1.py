#!/usr/bin/env python3
"""发 7 个电机，但只观察 j1 的 POS 是否变化（排查并发问题）。"""
import sys, time
sys.path.insert(0,'.')
import damiao_can, dm_mit
from leader_teleop import find_usb_serial

bus = damiao_can.DamiaoCanBus(find_usb_serial(0x2E88, 0x4603), 1_000_000)

print("发7个电机，只读 j1(can_id=18) POS，转 j1 看变不变，Ctrl+C退出")
print(f"{'POS':>8} {'角度°':>8}")
last = None
try:
    while True:
        t = time.time()
        while time.time() - t < 0.05:
            for i in range(7):
                bus.send(i+1, dm_mit.build_mit(0,0,0,0,0))
            r = bus.recv(timeout_ms=3)
            if r:
                cid, data = r
                if cid == 18:
                    pos = (data[1]<<8) | data[2]
                    q = dm_mit.parse_feedback(data)['q']
                    if pos != last:
                        print(f"{pos:>8} {q*57.3:>+8.1f}")
                        last = pos
except KeyboardInterrupt:
    pass
finally:
    bus.close()
    print("[退出]")
