#!/usr/bin/env python3
"""
读取主臂 j1 电机角度

用法：
  python3 read_j1.py              # 单次读取
  python3 read_j1.py --watch      # 连续实时显示（Ctrl+C 退出）
  python3 read_j1.py -n 20        # 连续读 20 次，间隔 0.5s
"""
import argparse
import math
import sys
import time

sys.path.insert(0, '.')
import damiao_can
import dm_mit
import yaml
from leader_teleop import find_usb_serial


def read_j1(bus, timeout=0.5):
    q = None
    err = None
    t = time.time()
    while time.time() - t < timeout:
        bus.send(2, dm_mit.build_mit(0, 0, 0, 0, 0))
        r = bus.recv(timeout_ms=5)
        if r and r[0] == 0x12:
            fb = dm_mit.parse_feedback(r[1])
            q, err = fb['q'], fb['err']
    return q, err


def main():
    ap = argparse.ArgumentParser(description="读取主臂 j1 角度")
    ap.add_argument('--watch', action='store_true', help='连续实时显示')
    ap.add_argument('-n', type=int, default=1, help='读取次数')
    ap.add_argument('--interval', type=float, default=0.5, help='间隔秒')
    args = ap.parse_args()

    cfg = yaml.safe_load(open('config.yaml', encoding='utf-8'))
    off = cfg['leader_q_offset'][1]
    sign = cfg['leader_urdf_sign'][1]

    port = find_usb_serial(0x2E88, 0x4603)
    if port is None:
        print("❌ 未找到达妙 USB-CAN")
        return 1
    bus = damiao_can.DamiaoCanBus(port, 1_000_000)

    def show(i):
        q, err = read_j1(bus)
        if q is None:
            print(f"[{i}] j1: 无反馈")
            return
        q_urdf = sign * (q + off)
        print(f"[{i}] j1 电机读数 = {q:+.4f} rad ({math.degrees(q):+8.2f}°)"
              f" | URDF角 = {q_urdf:+.4f} rad | err={err}")

    try:
        if args.watch:
            i = 0
            print("连续显示 j1（Ctrl+C 退出）")
            while True:
                show(i)
                i += 1
                time.sleep(args.interval)
        else:
            for i in range(args.n):
                show(i + 1)
                if i < args.n - 1:
                    time.sleep(args.interval)
    except KeyboardInterrupt:
        print("\n[退出]")
    finally:
        bus.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
