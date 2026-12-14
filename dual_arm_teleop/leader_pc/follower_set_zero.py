#!/usr/bin/env python3
"""
从臂 7 电机设零点（经 C 板，以当前姿态为电机零 + 关节零）。

流程（每步都安全）：
  1. ENABLE(0x7F)：电机使能并保持当前位置（锚定无跳变），开始回反馈
  2. 读 STATUS 获得当前关节读数 q_now（温度 >0 说明反馈真实）
  3. SET_ZERO(0x7F)：对 7 电机发 FE（达妙回零，掉电保持）；固件同步
     zero_offset 使关节读数不变
  4. SET_OFFSETS(全 0)：把关节零位重定义到当前姿态（固件目标随偏移平移，
     电机指令连续、无跳变——v0.2 起）
  5. 回读 STATUS 验证全部 |q| < 0.02

说明：FE 零位存在电机 EEPROM 里，掉电保持；固件配置表 zero_offset 保持
默认 0，无需重编译——重启后该姿态仍是 0。

用法：python3 follower_set_zero.py [--port /dev/ttyACMx] [--yes]
"""
import argparse
import sys
import time

sys.path.insert(0, '.')
import serial as pyserial
import serial_proto
from leader_teleop import find_usb_serial


class Board:
    def __init__(self, port):
        self.ser = pyserial.Serial(port, 115200, timeout=0.1)
        self.seq = 0
        self.parser = serial_proto.StreamParser()
        self.state = None
        self.stop_reason = None
        self.joints = [{'pos': 0.0, 'temp': 0} for _ in range(7)]
        self.ack = 0
        self.nack = 0

    def cmd(self, cmd, payload=b''):
        self.seq = (self.seq + 1) & 0xFF
        self.ser.write(serial_proto.build_frame(cmd, self.seq, payload))

    def poll(self, dur):
        t0 = time.time()
        last_ping = 0.0
        while time.time() - t0 < dur:
            # 周期性 GET_STATUS 喂通信看门狗（任何有效帧都会刷新 last_frame_ms）
            now = time.time()
            if now - last_ping > 0.2:
                last_ping = now
                self.cmd(serial_proto.CMD_GET_STATUS)
            chunk = self.ser.read(512)
            if not chunk:
                continue
            for b in chunk:
                frame = self.parser.feed(b)
                if frame is None:
                    continue
                c, _s, payload = frame
                if c == serial_proto.RSP_STATUS:
                    st = serial_proto.parse_status(payload)
                    if st:
                        if st['state'] != self.state:
                            print(f"  [状态变化] {self.state} → {st['state']} "
                                  f"（stop_reason={st['stop_reason']}）")
                        self.state = st['state']
                        self.stop_reason = st['stop_reason']
                        self.joints = st['joints']
                elif c == serial_proto.RSP_ACK:
                    self.ack += 1
                elif c == serial_proto.RSP_NACK:
                    self.nack += 1
                    if len(payload) >= 2:
                        print(f"  [warn] NACK cmd={payload[0]} code={payload[1]}")

    def positions(self):
        return [j['pos'] for j in self.joints]


def main():
    ap = argparse.ArgumentParser(description="从臂 7 电机设零点")
    ap.add_argument('--port', default=None)
    ap.add_argument('--yes', action='store_true')
    args = ap.parse_args()

    port = args.port or find_usb_serial(0xCAFE, 0x4001)
    if port is None:
        print("❌ 未找到 C 板 USB-CDC（cafe:4001），请插上 micro-USB")
        return 1
    print(f"[ok] C 板 {port} 已打开")

    b = Board(port)
    b.poll(0.3)
    print(f"[状态] 上电状态 = {b.state}（0=失能 1=保持 2=跟随 3=急停锁存）")

    # 0. 若板处于 STOPPED 锁存：先失能清掉电机状态，再复位
    #    （⚠️ 失能瞬间电机失去保持力矩，臂会下垂——请扶住从臂！）
    if b.state == 3:
        print("⚠️ 板处于急停锁存：先失能再复位。失能瞬间从臂会下垂，请扶住！")
        if not args.yes:
            try:
                time.sleep(3)
            except KeyboardInterrupt:
                return 0
        b.cmd(serial_proto.CMD_DISABLE, serial_proto.pack_mask(0x7F))
        b.poll(0.3)
        b.cmd(serial_proto.CMD_RESET_STOP)
        b.poll(0.2)
        print(f"[状态] 失能+复位后状态 = {b.state}")
    else:
        b.cmd(serial_proto.CMD_RESET_STOP)
        b.poll(0.15)
        print(f"[状态] 复位后状态 = {b.state}")

    # 1. 使能（电机保持当前姿态，锚定无跳变）；与上帧间隔保持 <500ms
    if not args.yes:
        print(">>> 即将使能从臂 7 电机（保持当前位置，无跳变），3 秒后执行，Ctrl+C 取消 <<<")
        try:
            time.sleep(3)
        except KeyboardInterrupt:
            print("已取消")
            return 0
    b.cmd(serial_proto.CMD_ENABLE, serial_proto.pack_mask(0x7F))
    b.poll(0.2)
    b.poll(1.5)  # 等反馈与 STATUS（连续收帧，喂看门狗）
    q_now = b.positions()
    temps = [j['temp'] for j in b.joints]
    print(f"使能后读数: ({' '.join(f'{v:+7.3f}' for v in q_now)})")
    print(f"电机温度:   {temps}（全 0 = 反馈异常，中止）")
    if all(t == 0 for t in temps):
        print("❌ 未收到真实电机反馈——检查从臂 CAN 接线/电源/电机 ID")
        return 1

    # 2. SET_ZERO：电机 FE 回零（固件补偿 offset，读数不变）
    b.cmd(serial_proto.CMD_SET_ZERO, serial_proto.pack_mask(0x7F))
    b.poll(0.8)
    print(f"SET_ZERO 后读数（应基本不变）: "
          f"({' '.join(f'{v:+7.3f}' for v in b.positions())})")

    # 3. SET_OFFSETS(全 0)：关节零位重定义到当前姿态
    b.cmd(serial_proto.CMD_SET_OFFSETS, serial_proto.pack_set_offsets([0.0] * 7))
    b.poll(0.8)

    # 4. 验证
    q_new = b.positions()
    print(f"设零后读数: ({' '.join(f'{v:+7.4f}' for v in q_new)})")
    if all(abs(v) < 0.02 for v in q_new):
        print("✅ 从臂 7 电机已归零（电机 FE 掉电保持；关节读数当前为 0）")
    else:
        print("⚠️ 部分关节未完全归零，重跑一次")

    # 5. 保持使能（电机托住当前姿态）？给用户选择：默认保持使能
    print()
    print("说明：")
    print("  1) FE 零位存于电机 EEPROM，掉电保持；固件 zero_offset 仍为默认 0，")
    print("     无需重编译——重启后此姿态读数仍为 0")
    print("  2) 当前电机处于使能保持状态（位置模式托住姿态）；如需失能请自行")
    print("     发送 DISABLE（注意失能后臂会下垂，需支撑）")
    print("  3) 若当前姿态 ≠ 主臂零位姿态的镜像，主从镜像会有固定偏差——")
    print("     把主从读数差填 leader_pc/config.yaml 的 mirror_offset")
    return 0


if __name__ == '__main__':
    sys.exit(main())
