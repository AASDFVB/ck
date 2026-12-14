#!/usr/bin/env python3
"""
从臂一键恢复：失能 → 复位锁停 → 报告状态 →（可选）重新使能
用法：
  python3 follower_recover.py            # 只失能+复位+报告
  python3 follower_recover.py --enable   # 恢复后重新使能 7 电机并验证
"""
import argparse
import sys
import time

import serial as pyserial

sys.path.insert(0, '.')
import serial_proto
from leader_teleop import find_usb_serial


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--enable', action='store_true', help='恢复后重新使能并验证')
    ap.add_argument('--mask', default='0x7F',
                    help='使能掩码（0x0F=仅j0-j3，0x70=仅j4-j6，0x7F=全部）')
    args = ap.parse_args()

    port = find_usb_serial(0xCAFE, 0x4001)
    if port is None:
        print("❌ 未找到从臂 C 板（cafe:4001），检查 USB 线")
        return 1
    print(f"[ok] C 板 {port}")

    s = pyserial.Serial(port, 115200, timeout=0.1)
    s.reset_input_buffer()  # 丢弃历史刷屏残留
    p = serial_proto.StreamParser()
    seq = 0
    latest = None
    infos = []

    def cmd(c, pl=b''):
        nonlocal seq
        seq = (seq + 1) & 255
        s.write(serial_proto.build_frame(c, seq, pl))

    def poll(sec):
        """周期读取，同时每 200ms 发 GET_STATUS 喂通信看门狗"""
        nonlocal latest
        end = time.time() + sec
        last_ping = 0.0
        while time.time() < end:
            now = time.time()
            if now - last_ping >= 0.2:
                last_ping = now
                cmd(serial_proto.CMD_GET_STATUS)
            for b in s.read(512):
                fr = p.feed(b)
                if fr is None:
                    continue
                c, _s, payload = fr
                if c == serial_proto.RSP_STATUS:
                    st = serial_proto.parse_status(payload)
                    if st:
                        latest = st
                elif c == serial_proto.RSP_INFO:
                    infos.append(payload.decode(errors='replace'))

    def show(tag):
        if latest is None:
            print(f"{tag} 无 STATUS")
            return
        temps = [j['temp'] for j in latest['joints']]
        online = sum(1 for t in temps if t > 0)
        print(f"{tag} state={latest['state']}（0失能 1保持 2跟随 3锁停）"
              f" 电机在线 {online}/7 温度 {temps}")
        can = latest.get('can')
        if can:
            for name in ('can1', 'can2'):
                c = can[name]
                lec = {0: '无', 1: '位错', 2: '格式', 3: 'ACK', 4: '被动',
                       5: '填充', 6: 'CRC'}.get(c['lec'], '?')
                print(f"  {name}: 收{c['rx_cnt']} 丢{c['tx_drop']} "
                      f"TEC={c['tec']} REC={c['rec']} 最后错误={lec}")
        if latest.get('fb_age'):
            print(f"  反馈年龄(ms): {latest['fb_age']}")

    poll(0.5)
    show("初始:")

    # 1. 失能（STOPPED 下也允许，清掉 j1 联锁和刷屏）
    cmd(serial_proto.CMD_DISABLE, serial_proto.pack_mask(0x7F))
    poll(0.3)
    show("失能后:")

    # 2. 复位锁停
    cmd(serial_proto.CMD_RESET_STOP)
    poll(0.3)
    show("复位后:")

    if latest and latest['state'] == 3:
        print("⚠️ 复位后仍在锁停（可能有电机故障仍成立）")
        for i in infos[-5:]:
            print("  [info]", i)

    # 3. 可选：重新使能
    if args.enable:
        mask = int(args.mask, 16) & 0x7F
        expect = sum(1 for i in range(7) if mask & (1 << i))
        cmd(serial_proto.CMD_ENABLE, serial_proto.pack_mask(mask))
        poll(2.0)
        show(f"使能后(mask={mask:#x}):")
        if latest:
            temps = [j['temp'] for j in latest['joints']]
            online = sum(1 for t in temps if t > 0)
            if latest['state'] != 3 and online >= expect:
                print(f"✅ 恢复完成：{online}/7 电机在线（本次使能 {expect} 个）")
            else:
                print("❌ 仍有问题，最近的 INFO：")
                for i in infos[-8:]:
                    print("  [info]", i)
    else:
        print("恢复流程完成（未使能）。用 leader_teleop.py 走后续流程")

    s.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
