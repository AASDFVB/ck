#!/usr/bin/env python3
"""
双链路自检：主臂 7 电机反馈 + 从臂 C 板 STATUS，一条命令出结论。
用法：python3 check_links.py
退出码：0=全部正常，1=有异常
"""
import sys
import time

sys.path.insert(0, '.')
import serial as pyserial
import damiao_can
import dm_mit
import serial_proto
from leader_teleop import find_usb_serial


def check_leader(port):
    """主臂：达妙 USB-CAN ping 7 电机（零力矩帧）"""
    try:
        bus = damiao_can.DamiaoCanBus(port, 1_000_000)
    except Exception as e:
        print(f"主臂（{port}）: ❌ 打开失败 {e}")
        return False
    n = [0] * 7
    q = [0.0] * 7
    t0 = time.time()
    while time.time() - t0 < 1.5:
        for i in range(7):
            bus.send(i + 1, dm_mit.build_mit(0, 0, 0, 0, 0))
        t1 = time.time()
        while time.time() - t1 < 0.06:
            r = bus.recv(timeout_ms=5)
            if r is None:
                break
            cid, data = r
            i = cid - 0x11
            if 0 <= i < 7:
                n[i] += 1
                q[i] = dm_mit.parse_feedback(data)['q']
    bus.close()
    ok = all(x > 3 for x in n)
    print(f"主臂（{port}）: {'✅' if ok else '❌'} 反馈计数 {n}")
    if any(x > 0 for x in n):
        print("  读数:", ' '.join(f"{v:+.3f}" for v in q))
    return ok


def check_follower(port):
    """从臂：C 板 STATUS"""
    try:
        s = pyserial.Serial(port, 115200, timeout=0.3)
    except Exception as e:
        print(f"从臂（{port}）: ❌ 打开失败 {e}")
        return False
    p = serial_proto.StreamParser()
    seq = 0
    latest = None

    def cmd(c, pl=b''):
        nonlocal seq
        seq = (seq + 1) & 255
        s.write(serial_proto.build_frame(c, seq, pl))

    cmd(serial_proto.CMD_GET_STATUS)
    end = time.time() + 1.0
    while time.time() < end:
        for b in s.read(512):
            fr = p.feed(b)
            if fr and fr[0] == serial_proto.RSP_STATUS:
                st = serial_proto.parse_status(fr[2])
                if st:
                    latest = st
    s.close()
    if latest is None:
        print(f"从臂（{port}）: ❌ 无 STATUS")
        return False
    temps = [j['temp'] for j in latest['joints']]
    motors_alive = sum(1 for t in temps if t > 0)
    print(f"从臂（{port}）: state={latest['state']} "
          f"（0失能 1保持 2跟随 3锁停） 电机在线 {motors_alive}/7 温度 {temps}")
    print("  读数:", ' '.join(f"{j['pos']:+.3f}" for j in latest['joints']))
    return True


def main():
    port_leader = find_usb_serial(0x2E88, 0x4603)
    port_follower = find_usb_serial(0xCAFE, 0x4001)
    print("== 双链路自检 ==")
    if port_leader is None:
        print("主臂: ❌ 未找到达妙 USB-CAN（2e88:4603）")
        ok1 = False
    else:
        ok1 = check_leader(port_leader)
    if port_follower is None:
        print("从臂: ❌ 未找到 C 板 USB-CDC（cafe:4001）")
        ok2 = False
    else:
        ok2 = check_follower(port_follower)
    print("== 结论:", "✅ 全部正常" if ok1 and ok2 else "⚠️ 有异常（见上）", "==")
    return 0 if (ok1 and ok2) else 1


if __name__ == '__main__':
    sys.exit(main())
