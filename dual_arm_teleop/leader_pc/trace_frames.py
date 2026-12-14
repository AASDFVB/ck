#!/usr/bin/env python3
"""逐帧打印两个程序的 MIT 帧，找出任何字段差异。
用法: python3 trace_frames.py [gravity_check|leader_teleop]
"""
import sys, time
sys.path.insert(0, '.')
import yaml, dm_mit

mode = sys.argv[1] if len(sys.argv) > 1 else 'both'
cfg = yaml.safe_load(open('config.yaml', encoding='utf-8'))

print("="*70)
print(f"config.yaml: p_max={cfg['p_max']} v_max={cfg['v_max']} t_max={cfg['t_max']}")
print(f"             axis_scale={cfg['gravity_axis_scale']}")
print(f"             passive_kd={cfg['passive_kd']}")
print(f"             offset={cfg['leader_q_offset']}")
print(f"             sign={cfg['leader_urdf_sign']} tau_sign={cfg['leader_tau_sign']}")
print("="*70)

# 模拟 gravity_check 的帧
import gravity_comp
off = cfg['leader_q_offset']
g = gravity_comp.build_gravity_comp(cfg['gravity_urdf_path'], [1]*7, 1.0, off,
                                    tau_signs=[1]*7)
q_test = [0.0]*7
tau_gc = g(q_test)
AXIS_GC = [0.0, 1.2, 3.5, 3.1, 3.5, 0.0, 0.0]
KD_GC = [0.5, 1.5, 1.8, 1.3, 0.6, 0.4, 0.4]
KP_GC = [0.0]*7
print("\n【gravity_check.py】q=0 时下发的帧:")
for i in range(7):
    t_val = tau_gc[i]*AXIS_GC[i]
    t_val = max(-8.0, min(8.0, t_val))
    # gravity_check 调用 build_mit 时【不传 p_max/v_max/t_max】→ 用默认值
    frame_gc = dm_mit.build_mit(0.0, 0.0, KP_GC[i], KD_GC[i], t_val)
    print(f"  j{i}: tau={t_val:+6.2f} kp={KP_GC[i]:.1f} kd={KD_GC[i]:.1f} "
          f"p_des={0.0:+.3f}  frame={frame_gc.hex()}")

# 模拟 leader_teleop 的帧
g2 = gravity_comp.build_gravity_comp(cfg['gravity_urdf_path'], cfg['leader_urdf_sign'],
                                      cfg['gravity_scale'], off,
                                      tau_signs=cfg['leader_tau_sign'])
tau_lt = g2(q_test)
print("\n【leader_teleop.py】q=0 时下发的帧:")
for i in range(7):
    t_val = tau_lt[i]*cfg['gravity_axis_scale'][i] + cfg['gravity_ff_tau'][i]
    t_val = max(-8.0, min(8.0, t_val))
    # leader_teleop 传了 config 的 p_max/v_max/t_max
    frame_lt = dm_mit.build_mit(0.0, 0.0, 0.0, cfg['passive_kd'][i], t_val,
                                 cfg['p_max'], cfg['v_max'], cfg['t_max'])
    print(f"  j{i}: tau={t_val:+6.2f} kp=0.0 kd={cfg['passive_kd'][i]:.1f} "
          f"p_des={0.0:+.3f}  frame={frame_lt.hex()}")

print("\n" + "="*70)
print("帧字节对比（第一个关节 j0）:")
f1 = dm_mit.build_mit(0.0,0.0,0.0,KD_GC[0],max(-8,min(8,tau_gc[0]*AXIS_GC[0])))
f2 = dm_mit.build_mit(0.0,0.0,0.0,cfg['passive_kd'][0],
                      max(-8,min(8,tau_lt[0]*cfg['gravity_axis_scale'][0])),
                      cfg['p_max'],cfg['v_max'],cfg['t_max'])
print(f"  gravity_check:  {f1.hex()}")
print(f"  leader_teleop:  {f2.hex()}")
print(f"  相同: {'✅' if f1==f2 else '❌ 不同！'}")
