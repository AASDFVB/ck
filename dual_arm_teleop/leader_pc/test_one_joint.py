#!/usr/bin/env python3
"""单关节逐一测试重力补偿：只给一个关节补偿，其他关节纯阻尼。
用法：python3 test_one_joint.py 2   （测 j2）
"""
import sys, time, math
sys.path.insert(0, '.')
import damiao_can, dm_mit, yaml, gravity_comp
from leader_teleop import find_usb_serial

idx = int(sys.argv[1]) if len(sys.argv) > 1 else 1
cfg = yaml.safe_load(open('config.yaml', encoding='utf-8'))
off = cfg['leader_q_offset']
scale = cfg['gravity_axis_scale']
g = gravity_comp.build_gravity_comp(cfg['gravity_urdf_path'],
                                    cfg['leader_urdf_sign'], 1.0, off,
                                    tau_signs=cfg['leader_tau_sign'])
bus = damiao_can.DamiaoCanBus(find_usb_serial(0x2E88, 0x4603), 1_000_000)

q = [0.0]*7; got = [False]*7
# 读真实位置
t = time.time()
while time.time()-t < 1.5 and not all(got):
    for i in range(7):
        bus.send(i+1, dm_mit.build_mit(0,0,0,0,0))
    r = bus.recv(timeout_ms=3)
    if r:
        i = r[0]-0x11
        if 0 <= i < 7: q[i] = dm_mit.parse_feedback(r[1])['q']; got[i]=True

print(f"只测 j{idx}（其他关节纯阻尼，无补偿）")
print(f"j{idx} 起始 q={q[idx]:+.3f} rad ({math.degrees(q[idx]):+.1f}°)")
print(f"j{idx} 补偿倍数 = {scale[idx]}")
print("3 秒后开始，请扶住主臂，注意只动这一个关节（Ctrl+C 紧急停）\n")
time.sleep(3)

for i in range(7):
    bus.send(i+1, dm_mit.ENABLE_FRAME)
time.sleep(0.1)

t0 = time.monotonic(); last = 0
try:
    while True:
        tau_all = g(q)
        for i in range(7):
            if i == idx:
                t_val = max(-8.0, min(8.0, tau_all[i]*scale[i]))
            else:
                t_val = 0.0   # 其他关节不给补偿
            bus.send(i+1, dm_mit.build_mit(q[i], 0.0, 0.0,
                                           cfg['passive_kd'][i], t_val))
        r = bus.recv(timeout_ms=3)
        if r:
            i = r[0]-0x11
            if 0 <= i < 7: q[i] = dm_mit.parse_feedback(r[1])['q']
        now = time.monotonic()
        if now - last > 0.3:
            last = now
            tau = g(q)[idx]*scale[idx]
            print(f"t={now-t0:5.1f}s  q={q[idx]:+7.3f} ({math.degrees(q[idx]):+7.1f}°)"
                  f"  τ={tau:+6.2f} Nm")
except KeyboardInterrupt:
    pass
finally:
    for _ in range(2):
        for i in range(7):
            bus.send(i+1, dm_mit.DISABLE_FRAME)
        time.sleep(0.1)
    bus.close()
    print("\n[已失能]")
