#!/usr/bin/env python3
"""
主臂急停工具：强制失能所有电机（任何程序崩溃后用它兜底）

用法：
  python3 leader_kill.py          # 失能并验证
  python3 leader_kill.py --check  # 只查询当前使能状态，不下发指令

原理：达妙电机使能时会持续主动回传反馈帧；失能后停嘴。
      因此"有没有一直在回话"就是最可靠的使能判据。
"""
import argparse
import sys
import time

sys.path.insert(0, '.')
import damiao_can
import dm_mit
import socketcan_raw
from leader_teleop import find_usb_serial

N = 7


def open_bus():
    port = find_usb_serial(0x2E88, 0x4603)
    if port is not None:
        print(f"[ok] 达妙 USB-CAN {port}")
        return damiao_can.DamiaoCanBus(port, 1_000_000)
    for dev in ('can0', 'slcan0'):
        try:
            bus = socketcan_raw.CanBus(dev)
            print(f"[ok] SocketCAN {dev}")
            return bus
        except Exception:
            continue
    raise SystemExit("❌ 未找到主臂 CAN 适配器")


def check(bus, seconds=1.0):
    """纯监听：统计收到的帧数 + err 位"""
    frames = 0
    errs = {}
    t_end = time.time() + seconds
    while time.time() < t_end:
        try:
            r = bus.recv(timeout_ms=10)
        except Exception:
            break
        if r is None:
            continue
        frames += 1
        i = r[0] - 0x11
        if 0 <= i < N:
            errs[i] = dm_mit.parse_feedback(r[1])['err']
    return frames, errs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--check', action='store_true', help='只检查状态')
    args = ap.parse_args()

    bus = open_bus()

    if args.check:
        frames, errs = check(bus)
        print(f"1 秒内收到 {frames} 帧, err={errs}")
        if not errs:
            print("✅ 电机全部失能（不回话）")
        elif all(v == 0 for v in errs.values()):
            print("✅ err 全 0 = 失能")
        elif any(v == 1 for v in errs.values()):
            print("⚠️ 仍在使能（绿灯）——运行 python3 leader_kill.py 失能")
        else:
            print(f"⚠️ 有故障: {errs}")
        bus.close()
        return 0

    print("① 静默 0.8s，让所有残留 MIT 帧发完…")
    time.sleep(0.8)
    while True:
        try:
            if bus.recv(timeout_ms=3) is None:
                break
        except Exception:
            break

    print("② 慢速发送 DISABLE（每轴 100ms 间隔，确保送达）…")
    ser = getattr(bus, 'ser', None)
    for rnd in range(2):
        for i in range(N):
            try:
                bus.send(i + 1, dm_mit.DISABLE_FRAME)
                if ser is not None:
                    ser.flush()
            except Exception as e:
                print(f"   发送失败 j{i}: {e}")
            time.sleep(0.1)
        print(f"   第 {rnd + 1} 轮完成")
    time.sleep(0.6)

    print("③ 验证…")
    frames, errs = check(bus, 1.2)
    bus.close()

    if not errs:
        print("✅ 已失能（电机不回话，看灯应为红色）")
    elif all(v == 0 for v in errs.values()) and frames < 20:
        print(f"✅ 已失能（err 全 0，{frames} 帧后安静）")
    else:
        print(f"⚠️ 仍可能使能: {frames} 帧, err={errs}")
        print("   → 请直接断开主臂 24V 电源")
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
