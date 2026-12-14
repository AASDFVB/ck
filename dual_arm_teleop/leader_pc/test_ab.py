#!/usr/bin/env python3
"""重力补偿 A/B 对照：5 秒无补偿（纯阻尼）→ 5 秒你的完整补偿。
完全用 config.yaml 的参数（axis_scale / pass ive_kd / tau_sign），
唯一区别是补偿开关。用于判断补偿方向/大小是否正确。
"""
import sys, time, math
sys.path.insert(0, '.')
import damiao_can, dm_mit, yaml, gravity_comp
from leader_teleop import find_usb_serial

cfg = yaml.safe_load(open('config.yaml', encoding='utf-8'))
off = cfg['leader_q_offset']
scale = cfg['gravity_axis_scale']
kd_all = cfg['passive_kd']
g = gravity_comp.build_gravity_comp(cfg['gravity_urdf_path'],
                                    cfg['leader_urdf_sign'], 1.0, off,
                                    tau_signs=cfg['leader_tau_sign'])
bus = damiao_can.DamiaoCanBus(find_usb_serial(0x2E88, 0x4603), 1_000_000)

q = [0.0]*7; got = [False]*7
t = time.time()
while time.time()-t < 1.5 and not all(got):
    for i in range(7):
        bus.send(i+1, dm_mit.build_mit(0,0,0,0,0))
    r = bus.recv(timeout_ms=3)
    if r:
        i = r[0]-0x11
        if 0 <= i < 7: q[i] = dm_mit.parse_feedback(r[1])['q']; got[i]=True

q0 = list(q)
print("起始位姿:", ' '.join(f"{v:+.3f}" for v in q0))
print("\n阶段1 [0-5s]  纯阻尼（无重力补偿）——观察臂怎么动")
print("阶段2 [5-10s] 你的完整重力补偿（axis_scale=%s）" % scale)
print("\n请扶住主臂，随时 Ctrl+C\n")
time.sleep(4)

for i in range(7):
    bus.send(i+1, dm_mit.ENABLE_FRAME)
time.sleep(0.1)

t0 = time.monotonic(); last = 0; phase = 0
try:
    while True:
        now = time.monotonic()
        elapsed = now - t0
        comp_on = elapsed >= 5.0
        if comp_on and phase == 0:
            phase = 1
            print("\n=== 切换到：完整重力补偿 ===\n")
        tau_all = g(q)
        for i in range(7):
            t_val = tau_all[i]*scale[i] if comp_on else 0.0
            t_val = max(-8.0, min(8.0, t_val))
            bus.send(i+1, dm_mit.build_mit(q0[i], 0.0, 0.0, kd_all[i], t_val))
        r = bus.recv(timeout_ms=3)
        if r:
            i = r[0]-0x11
            if 0 <= i < 7: q[i] = dm_mit.parse_feedback(r[1])['q']
        if now - last > 0.3:
            last = now
            d = [q[i]-q0[i] for i in range(7)]
            print(f"{'补偿' if comp_on else '纯阻尼'} t={elapsed:5.1f}s  漂移: " +
                  ' '.join(f"{v:+6.3f}" for v in d))
except KeyboardInterrupt:
    pass
finally:
    for _ in range(2):
        for i in range(7):
            bus.send(i+1, dm_mit.DISABLE_FRAME)
        time.sleep(0.1)
    bus.close()
    print("\n[已失能]")
