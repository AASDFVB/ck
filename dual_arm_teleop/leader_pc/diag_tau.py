#!/usr/bin/env python3
"""只轮询 j1，带阻尼保持，显示 j1 角度 + 重力补偿 τ_j1。

用于判断主臂竖起来的原因：τ_j1 负=往上托，正=往下。
"""
import sys, time, math
sys.path.insert(0, '.')
import damiao_can, dm_mit, yaml, gravity_comp
from leader_teleop import find_usb_serial

cfg = yaml.safe_load(open('config.yaml', encoding='utf-8'))
off = cfg['leader_q_offset']
g = gravity_comp.build_gravity_comp(cfg['gravity_urdf_path'],
                                    cfg['leader_urdf_sign'], 1.0, off,
                                    tau_signs=cfg['leader_tau_sign'])

bus = damiao_can.DamiaoCanBus(find_usb_serial(0x2E88, 0x4603), 1_000_000)

q = [0.0] * 7
print("j1 角度 + 重力补偿 τ_j1（带阻尼，主臂不会自己动）")
print(f"{'j1角度(°)':>10} {'j1(rad)':>9} {'τ_j1(Nm)':>9}  方向")
try:
    bus.send(2, dm_mit.ENABLE_FRAME)
    last = time.time()
    while True:
        # 只轮询 j1（ID=2），给阻尼 0.5 保持
        bus.send(2, dm_mit.build_mit(q[1], 0.0, 0.0, 0.5, 0.0))
        r = bus.recv(timeout_ms=5)
        if r:
            cid, data = r
            if cid == 18:
                q[1] = dm_mit.parse_feedback(data)['q']
                if time.time() - last > 0.3:
                    last = time.time()
                    tau = g(q)
                    direction = "往上托" if tau[1] < 0 else "往下"
                    print(f"{math.degrees(q[1]):>+10.1f} {q[1]:>+9.4f} "
                          f"{tau[1]:>+9.3f}  {direction}")
except KeyboardInterrupt:
    pass
finally:
    for _ in range(2):
        bus.send(2, dm_mit.DISABLE_FRAME)
        time.sleep(0.1)
    bus.close()
    print("[已失能]")
