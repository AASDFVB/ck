#!/usr/bin/env python3
"""
主臂 7×DM4310 全部设零点（达妙 FE 命令，以当前姿态为 0）。

安全设计：
  1. 先读全部电机状态——任一电机处于使能(ERR=1)则中止
     （使能状态下设零会让位置环目标跳变，危险）
  2. 记录设零前读数（q_old），设零后回读验证全部 ≈ 0
  3. 输出 q_old：这是"URDF 零位 vs 新零位"的偏移量，
     填入 config.yaml 的 leader_q_offset 保持重力补偿正确

用法：python3 leader_set_zero.py [--port /dev/ttyACM0] [--yes]
"""
import argparse
import sys
import time

sys.path.insert(0, '.')
import damiao_can
import dm_mit


def read_all(bus, timeout_s=2.0):
    """诱导反馈并读取 7 电机 (q, err)"""
    q = [None] * 7
    err = [None] * 7
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        for i in range(7):
            bus.send(i + 1, dm_mit.build_mit(0.0, 0.0, 0.0, 0.0, 0.0))
        t0 = time.time()
        while time.time() - t0 < 0.08:
            r = bus.recv(timeout_ms=5)
            if r is None:
                break
            cid, data = r
            i = cid - 0x11
            if 0 <= i < 7:
                fb = dm_mit.parse_feedback(data)
                q[i] = fb['q']
                err[i] = fb['err']
        if all(v is not None for v in q):
            break
    return q, err


def main():
    ap = argparse.ArgumentParser(description="主臂 7 电机设零点")
    ap.add_argument('--port', default=None,
                    help='达妙 USB-CAN 串口（默认自动识别 2e88:4603）')
    ap.add_argument('--yes', action='store_true', help='跳过确认等待')
    args = ap.parse_args()

    if args.port is None:
        from leader_teleop import find_usb_serial
        args.port = find_usb_serial(0x2E88, 0x4603)
    if args.port is None:
        print("❌ 未找到达妙 USB-CAN（2e88:4603），请检查接线")
        return 1

    bus = damiao_can.DamiaoCanBus(args.port, 1000000)
    print(f"[ok] USB-CAN {args.port} 已打开")

    # 1. 读当前状态
    q_old, err = read_all(bus)
    if any(v is None for v in q_old):
        print("❌ 部分电机无反馈：", q_old)
        bus.close()
        return 1
    if any(e != 0 for e in err):
        print(f"❌ 有电机处于使能状态（err={err}）——设零会使位置环跳变，中止！")
        print("   请先失能主臂（程序里按 d）再执行本脚本")
        bus.close()
        return 1

    print("当前读数（设零后这些就是偏移量）:")
    print("  q_old = (" + ' '.join(f"{v:+8.4f}" for v in q_old) + ")")

    if not args.yes:
        print(">>> 3 秒后对全部 7 电机发送设零帧（FE），Ctrl+C 取消 <<<")
        try:
            time.sleep(3)
        except KeyboardInterrupt:
            print("已取消")
            bus.close()
            return 0

    # 2. 设零
    for i in range(7):
        bus.send(i + 1, dm_mit.ZERO_FRAME)
        time.sleep(0.05)
        for _ in range(3):
            bus.recv(timeout_ms=2)
    print("[ok] 7 帧 FE 已发送")

    # 3. 回读验证
    time.sleep(0.3)
    q_new, err_new = read_all(bus)
    if any(v is None for v in q_new):
        print("⚠️ 回读失败：", q_new)
    else:
        print("设零后读数:")
        print("  q_new = (" + ' '.join(f"{v:+8.4f}" for v in q_new) + ")")
        if all(abs(v) < 0.02 for v in q_new):
            print("✅ 全部电机已归零（|q| < 0.02 rad）")
        else:
            print("⚠️ 部分电机未完全归零（可能还在缓慢漂移，重跑一次）")

    bus.close()

    # 4. 指引
    print()
    print("后续配置提示：")
    print("  1) 若当前姿态 ≠ URDF 零位姿态，把上面 q_old 填入 config.yaml：")
    print("       leader_q_offset: [" + ', '.join(f"{v:.4f}" for v in q_old) + "]")
    print("     （重力补偿以 URDF 模型计算，需该偏移保持正确）")
    print("  2) 从臂应在其镜像姿态同样设零（C 板 CMD_SET_ZERO 或标定其 zero_offset），")
    print("     这样主从镜像的 mirror_offset 可保持全 0；否则把差值填 mirror_offset。")
    print("  3) FE 零位通常掉电保持；需要清除时用达妙上位机复位偏移。")
    return 0


if __name__ == '__main__':
    sys.exit(main())
