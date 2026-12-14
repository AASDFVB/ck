#!/usr/bin/env python3
"""
主臂遥操作主程序（第 2 步）：
  主臂 7×DM4310（USB-CAN，MIT 模式）直控 + 跨侧镜像映射 + FollowerGate
  → 从臂目标经 USB-CDC/UART 下发大疆 C 板。

用法：
  python3 leader_teleop.py [--config config.yaml] [--dry-run]

键位（单键，无需回车）：
  e / d     主臂电机使能 / 失能
  p / r     主臂被动拖动（kp=0+阻尼）/ 刚性保持
  E / D     C 板电机使能 / 失能（0x7F 全关节）
  f / g     镜像跟随门使能（对齐→跟随）/ 禁用
  s / x     从臂急停（锁存）/ 复位急停
  h         帮助
  q         安全退出（从臂保持 + 主臂 kp=0 阻尼）
"""
import argparse
import math
import os
import select
import signal
import sys
import termios
import threading
import time
import tty

import serial as pyserial
from serial.tools import list_ports
import yaml

import damiao_can
import dm_mit
import follower_gate
import gravity_comp
import mapper
import serial_proto
import socketcan_raw


def find_usb_serial(vid: int, pid: int):
    """按 VID:PID 在 /dev/serial/by-id 或枚举结果中找串口"""
    import glob
    import os
    import re
    for p in glob.glob('/dev/serial/by-id/*'):
        if f'{vid:04x}' in p.lower() and f'{pid:04x}' in p.lower():
            return os.path.realpath(p)
    for port in list_ports.comports():
        if getattr(port, 'vid', None) == vid and getattr(port, 'pid', None) == pid:
            return port.device
    return None


class LeaderTeleop:
    def __init__(self, cfg, dry_run=False):
        self.cfg = cfg
        self.dry_run = dry_run
        self.gate = follower_gate.FollowerGate(
            align_velocity=cfg['align_velocity'],
            align_tolerance=cfg['align_tolerance'],
            max_velocity=cfg['max_velocity'],
            max_step=cfg['max_step'],
            watchdog_timeout=cfg['watchdog_timeout'])
        self.mirror = mapper.MirrorMapper(
            cfg['mirror_sign'], cfg['mirror_offset'],
            cfg['leader_limit_lo'], cfg['leader_limit_hi'],
            cfg['follower_limit_lo'], cfg['follower_limit_hi'])

        self.bus = None
        self.ser = None
        self.leader_enabled = False
        self.passive = False
        self.leader_q = [0.0] * 7
        self._lock = threading.RLock()   # 保护 leader_q/leader_err（双线程访问）
        self.leader_q0 = [0.0] * 7   # 使能时锚定的起始位姿（MIT 参考位置）
        self.leader_seen = [False] * 7  # 每个关节是否已收到反馈
        self.leader_dq = [0.0] * 7
        self.leader_err = [0] * 7
        self.leader_temp = [0] * 7
        self.last_leader_fb = 0.0
        self.rigid_target = [0.0] * 7

        # 重力补偿（能量法，来自主臂 URDF 惯性参数）
        self.gravity_comp = None
        self.gravity_tau = [0.0] * 7
        self.last_gravity_t = 0.0
        if cfg.get('gravity_comp_enable', True):
            self.gravity_comp = gravity_comp.build_gravity_comp(
                cfg['gravity_urdf_path'],
                cfg.get('leader_urdf_sign'),
                cfg.get('gravity_scale', 1.0),
                cfg.get('leader_q_offset', [0.0] * 7),
                tau_signs=cfg.get('leader_tau_sign', None))
            print("[ok] 主臂重力补偿已加载（能量法，URDF 惯性参数）")

        self.follower_q = [0.0] * 7
        self.follower_state = serial_proto.ARM_DISABLED
        self.seq = 0
        self.ser_parser = serial_proto.StreamParser()
        self.nack_cnt = 0
        self.ack_cnt = 0
        self.running = True
        self.last_can_t = 0.0
        self.last_target_t = 0.0
        self.last_display_t = 0.0
        self.last_board_ping = 0.0

    # ---------- 通道 ----------
    def open(self):
        if self.dry_run:
            print("[dry-run] 模拟模式：不打开 CAN/串口，主臂用正弦轨迹仿真")
            self.leader_enabled = True
            self.gate.enable(self.follower_q)
            return
        # CAN 传输：达妙 USB-CAN（默认）或 socketcan
        transport = self.cfg.get('can_transport', 'damiao')
        if transport == 'damiao':
            dev = self.cfg.get('can_device') or \
                find_usb_serial(0x2E88, 0x4603)
            if dev is None:
                raise RuntimeError("未找到达妙 USB-CAN（VID:PID=2e88:4603），"
                                   "请在 config.yaml 的 can_device 指定")
            self.bus = damiao_can.DamiaoCanBus(dev,
                                               self.cfg.get('can_bitrate', 1000000))
            print(f"[ok] 达妙 USB-CAN {dev} 已打开（{self.cfg.get('can_bitrate', 1000000)}bps）")
        elif transport == 'socketcan':
            self.bus = socketcan_raw.CanBus(self.cfg['can_device'])
            print(f"[ok] SocketCAN {self.cfg['can_device']} 已打开")
        else:
            raise RuntimeError(f"未知 can_transport: {transport}")

        # 从臂端口：C 板 USB-CDC（自动识别 cafe:4001）或显式路径
        # ★ 绝不兜底到主臂 USB-CAN（2e88:4603）——两者会争抢同一个 tty，
        #   导致主臂控制线程崩溃、电机停在错误帧上（曾引发"乱动"）
        port = self.cfg.get('follower_port') or find_usb_serial(0xCAFE, 0x4001)
        if port is None:
            raise RuntimeError(
                "未找到 C 板 USB-CDC（cafe:4001）。\n"
                "  请插上 C 板的 micro-USB 数据线，或在 config.yaml 指定 follower_port。\n"
                "  （不会兜底到主臂 USB-CAN，否则两者争抢同一 tty 会让主臂失控）")
        # 二次校验：从臂串口不能和主臂 CAN 是同一个设备
        if os.path.realpath(port) == os.path.realpath(dev):
            raise RuntimeError(
                f"从臂串口与主臂 USB-CAN 指向同一设备 {port}，拒绝启动")
        self.ser = pyserial.Serial(port, self.cfg['follower_baud'], timeout=0.0)
        print(f"[ok] 从臂串口 {port} 已打开")

    def close(self):
        if self.bus:
            self.bus.close()
        if self.ser:
            self.ser.close()

    # ---------- 主臂 CAN ----------
    def send_leader_mit(self):
        """★ 与 gravity_check.py 的控制循环完全一致：
        - 每帧重算重力补偿
        - tau = gcomp(q) × AXIS_SCALE + FF_TAU，限幅 ±8
        - MIT 参考位置用 q0（使能时锚定的起始位姿），kp=0 时无影响
        - 被动模式 kp=0 + passive_kd；刚性模式 leader_kp/leader_kd
        """
        cfg = self.cfg
        with self._lock:
            q_now = list(self.leader_q)
        if self.gravity_comp is not None:
            self.gravity_tau = self.gravity_comp(q_now)
        axis_scale = cfg.get('gravity_axis_scale', [1.0] * 7)
        for i in range(7):
            if self.passive:
                kp, kd = 0.0, cfg['passive_kd'][i]
                pos = self.leader_q0[i]          # 与 gravity_check 的 q0 一致
            else:
                kp, kd = cfg['leader_kp'][i], cfg['leader_kd'][i]
                pos = self.rigid_target[i]
            tau = self.gravity_tau[i] * axis_scale[i] + cfg['gravity_ff_tau'][i]
            tau = max(-8.0, min(8.0, tau))
            frame = dm_mit.build_mit(pos, 0.0, kp, kd, tau,
                                     cfg['p_max'], cfg['v_max'], cfg['t_max'])
            self.bus.send(cfg['leader_motor_ids'][i], frame)

    def send_leader_cmd(self, frame: bytes):
        for i in range(7):
            self.bus.send(self.cfg['leader_motor_ids'][i], frame)

    def drain_can(self, now):
        while True:
            r = self.bus.recv(timeout_ms=0)
            if r is None:
                break
            can_id, data = r
            try:
                i = self.cfg['leader_fb_ids'].index(can_id)
            except ValueError:
                continue
            fb = dm_mit.parse_feedback(data, self.cfg['p_max'],
                                       self.cfg['v_max'], self.cfg['t_max'])
            with self._lock:
                self.leader_q[i] = fb['q']
                self.leader_dq[i] = fb['dq']
                self.leader_err[i] = fb['err']
                self.leader_temp[i] = fb['t_mos']
                self.leader_seen[i] = True
                self.last_leader_fb = now
            if fb['err'] >= dm_mit.ERR_FAULT_MIN:
                print(f"[!!] 主臂电机 {i} 故障码 0x{fb['err']:X}，"
                      f"切换被动阻尼 + 从臂急停")
                self.passive = True
                self.gate.estop()

    # ---------- 从臂串口 ----------
    def send_follower_cmd(self, cmd: int, payload: bytes = b''):
        self.seq = (self.seq + 1) & 0xFF
        self.ser.write(serial_proto.build_frame(cmd, self.seq, payload))

    def send_follower_target(self, target):
        self.seq = (self.seq + 1) & 0xFF
        self.ser.write(serial_proto.build_frame(
            serial_proto.CMD_SET_TARGET, self.seq,
            serial_proto.pack_set_target(0, target)))

    def drain_serial(self):
        while self.ser.in_waiting:
            chunk = self.ser.read(min(self.ser.in_waiting, 256))
            for b in chunk:
                frame = self.ser_parser.feed(b)
                if frame is None:
                    continue
                cmd, _seq, payload = frame
                if cmd == serial_proto.RSP_STATUS:
                    st = serial_proto.parse_status(payload)
                    if st:
                        self.follower_q = [j['pos'] for j in st['joints']]
                        self.follower_state = st['state']
                elif cmd == serial_proto.RSP_NACK:
                    self.nack_cnt += 1
                    if len(payload) >= 2:
                        print(f"[warn] 板 NACK cmd={payload[0]} code={payload[1]}")
                elif cmd == serial_proto.RSP_ACK:
                    self.ack_cnt += 1
                elif cmd == serial_proto.RSP_INFO:
                    print(f"[info] {payload.decode(errors='replace')}")

    # ---------- 主臂控制线程（独占，非阻塞） ----------
    def leader_loop(self):
        """★ 独立线程持续跑主臂 MIT 控制，不受串口/键盘/显示阻塞影响。
        节奏与 gravity_check.py 完全一致：发 7 帧 → 留 2ms 收反馈。"""
        while self.running:
            if not self.leader_enabled or self.dry_run:
                time.sleep(0.001)
                continue
            self.send_leader_mit()
            t_end = time.monotonic() + 0.002
            while time.monotonic() < t_end:
                self.drain_can(time.monotonic())

    # ---------- 主循环 ----------
    def control_loop(self):
        cfg = self.cfg
        # ★ 启动主臂控制线程（独占 CAN 发送/接收）
        if not self.dry_run:
            self.leader_thread = threading.Thread(
                target=self.leader_loop, daemon=True, name='leader-can')
            self.leader_thread.start()
            print("[ok] 主臂控制线程已启动（独立于串口/键盘，非阻塞）")

        while self.running:
            now = time.monotonic()

            if self.dry_run:
                self.sim_leader(now)
                self.follower_q = list(self.gate.target)  # 理想从臂
            else:
                self.drain_serial()
                # 主臂反馈超时 → 被动阻尼
                if self.leader_enabled and now - self.last_leader_fb > 0.2:
                    if not self.passive:
                        print("[warn] 主臂反馈超时 0.2s，强制被动阻尼")
                    self.passive = True

            self.handle_key()

            # 空闲心跳：跟随门未激活时周期性 GET_STATUS 喂 C 板通信看门狗
            if not self.dry_run and self.gate.state == self.gate.IDLE and \
                    now - self.last_board_ping >= 0.2:
                self.last_board_ping = now
                self.send_follower_cmd(serial_proto.CMD_GET_STATUS)

            # 从臂目标下发（100Hz）
            if now - self.last_target_t >= 1.0 / cfg['target_hz']:
                self.last_target_t = now
                self.step_follower()

            # 显示
            if now - self.last_display_t >= 0.5:
                self.last_display_t = now
                self.display()

            time.sleep(0.001)

    # ---------- 仿真主臂（dry-run） ----------
    def sim_leader(self, now):
        for i in range(7):
            lo = self.cfg['leader_limit_lo'][i]
            hi = self.cfg['leader_limit_hi'][i]
            mid = (lo + hi) / 2.0
            amp = (hi - lo) * 0.12
            self.leader_q[i] = mid + amp * math.sin(0.35 * now + i * 0.9)
            self.leader_err[i] = dm_mit.ERR_ENABLED

    # ---------- 从臂目标步进 ----------
    def step_follower(self):
        if self.gate.state == self.gate.IDLE:
            return
        qm, oor = self.mirror.map(self.leader_q)
        target, _state = self.gate.step(qm, self.follower_q,
                                        1.0 / self.cfg['target_hz'], oor)
        if self.gate.state == self.gate.STOPPED:
            return
        self.gate.mark_target()
        if not self.dry_run:
            self.send_follower_target(target)

    # ---------- 键盘 ----------
    def handle_key(self):
        if not select.select([sys.stdin], [], [], 0)[0]:
            return
        ch = sys.stdin.read(1)
        action = self._key_map.get(ch)
        if action is None:
            action = self._key_map.get(ch.lower())
        if action:
            action()

    def bind_keys(self):
        self._key_map = {
            'e': self.key_leader_enable,
            'd': self.key_leader_disable,
            'p': self.key_passive,
            'r': self.key_rigid,
            'E': self.key_board_enable,
            'D': self.key_board_disable,
            'f': self.key_gate_enable,
            'g': self.key_gate_disable,
            's': self.key_estop,
            'x': self.key_reset_stop,
            'q': self.key_quit,
            'h': self.key_help,
        }

    def anchor_rigid(self):
        self.rigid_target = [max(lo, min(hi, q)) for q, lo, hi in
                             zip(self.leader_q, self.cfg['leader_limit_lo'],
                                 self.cfg['leader_limit_hi'])]
        print("[ok] 刚性保持目标已锚定当前位姿")

    def key_leader_enable(self):
        if self.dry_run:
            self.leader_enabled = True
            print("[dry-run] 主臂使能")
            return
        # ★ 完全复刻 gravity_check.py 的使能流程：
        #   1) 探测反馈 200 次（每轮发 7 帧零力矩 + 3ms 收），读真实位置
        #   2) 记录 q0 作为 MIT 参考位置
        #   3) 发 ENABLE 帧
        n = 7
        sent = 0
        for _ in range(200):
            for i in range(n):
                self.bus.send(self.cfg['leader_motor_ids'][i],
                              dm_mit.build_mit(0, 0, 0, 0, 0))
            t = time.time()
            while time.time() - t < 0.003:
                self.drain_can(time.monotonic())
            sent += 1
            if all(v is not None for v in self.leader_seen):
                break
        alive = sum(1 for v in self.leader_seen if v)
        if alive == 0:
            print("⚠️ 主臂无反馈，检查 24V / CAN 线 / 拔插适配器")
            return
        print(f"电机在线 {alive}/7")
        self.leader_q0 = list(self.leader_q)   # ★ 锚定起始位姿
        print("起始位姿:", ' '.join(f"{v:+.3f}" for v in self.leader_q0))
        for i in range(n):
            self.bus.send(self.cfg['leader_motor_ids'][i], dm_mit.ENABLE_FRAME)
        time.sleep(0.05)
        self.leader_enabled = True
        self.passive = True   # 使能后直接被动（kp=0 + 重力补偿）
        print("[ok] 主臂使能：被动拖动（kp=0 + 重力补偿；r 切刚性保持）")

    def key_leader_disable(self):
        self.leader_enabled = False
        if not self.dry_run:
            self.send_leader_cmd(dm_mit.DISABLE_FRAME)
        print("[ok] 主臂失能（失去保持力矩，防坠落！）")

    def key_passive(self):
        self.passive = True
        print("[ok] 主臂被动拖动：kp=0 + 阻尼（松手停在原地）")

    def key_rigid(self):
        self.passive = False
        self.anchor_rigid()
        print("[ok] 主臂刚性保持")

    def key_board_enable(self):
        if not self.dry_run:
            self.send_follower_cmd(serial_proto.CMD_ENABLE,
                                   serial_proto.pack_mask(0x7F))
        print("[ok] 已发 C 板 ENABLE(0x7F)")

    def key_board_disable(self):
        if not self.dry_run:
            self.send_follower_cmd(serial_proto.CMD_DISABLE,
                                   serial_proto.pack_mask(0x7F))
        print("[ok] 已发 C 板 DISABLE(0x7F)")

    def key_gate_enable(self):
        if self.gate.enable(self.follower_q):
            print("[ok] 跟随门使能：ALIGNING（低速对齐镜像位姿）")
        else:
            print("[warn] 急停锁存中，先按 x 复位")

    def key_gate_disable(self):
        self.gate.disable()
        print("[ok] 跟随门禁用（保持最后目标）")

    def key_estop(self):
        self.gate.estop()
        if not self.dry_run:
            self.send_follower_cmd(serial_proto.CMD_ESTOP)
        print("[!!] 从臂急停（锁存冻结），按 x 复位")

    def key_reset_stop(self):
        if not self.dry_run:
            self.send_follower_cmd(serial_proto.CMD_RESET_STOP)
        self.gate.reset_stop(self.follower_q)
        print("[ok] 已复位急停，回到 ALIGNING")

    def key_quit(self):
        print("[ok] 退出：从臂冻结，主臂切被动阻尼")
        if not self.dry_run:
            self.send_follower_cmd(serial_proto.CMD_ESTOP)
        self.passive = True
        if self.leader_enabled and not self.dry_run:
            self.send_leader_mit()
        self.running = False

    def key_help(self):
        print("键位: e/d 主臂使能 | p/r 被动/刚性 | E/D 从臂使能 | "
              "f/g 跟随门 | s/x 急停/复位 | q 退出")

    # ---------- 显示 ----------
    def display(self):
        if self.dry_run:
            q = ' '.join(f"{v:+6.2f}" for v in self.leader_q)
            t = ' '.join(f"{v:+6.2f}" for v in self.gate.target)
            print(f"[{self.gate.state:9s}] leader=({q})")
            print(f"               target=({t})")
            return
        terr = ' '.join(f"{t:3d}" for t in self.leader_temp)
        print(f"[{time.strftime('%H:%M:%S')}] gate={self.gate.state:9s} "
              f"board={self.follower_state} err={self.leader_err} tmp={terr}")
        print(f"  leader =({' '.join(f'{v:+7.3f}' for v in self.leader_q)})")
        print(f"  follow =({' '.join(f'{v:+7.3f}' for v in self.follower_q)})")

    # ---------- 入口 ----------
    def run(self):
        self.bind_keys()
        self.open()
        # Ctrl+C / 被终止：与 q 相同的优雅退出（从臂急停 + 主臂被动收尾）
        signal.signal(signal.SIGINT, lambda s, f: self.key_quit())
        signal.signal(signal.SIGTERM, lambda s, f: self.key_quit())
        self.key_help()
        try:
            self.control_loop()
        finally:
            self.close()
            print("已退出")


def main():
    ap = argparse.ArgumentParser(description="主臂遥操作（MIT 直控 + 镜像映射）")
    ap.add_argument('--config', default='config.yaml')
    ap.add_argument('--dry-run', action='store_true',
                    help='不打开硬件：模拟主臂轨迹，验证映射/门/协议链路')
    args = ap.parse_args()

    with open(args.config, 'r', encoding='utf-8') as f:
        cfg = yaml.safe_load(f)

    # 限位双射检查（映射后主臂全域是否落在从臂限位内）
    m = mapper.MirrorMapper(cfg['mirror_sign'], cfg['mirror_offset'],
                            cfg['leader_limit_lo'], cfg['leader_limit_hi'],
                            cfg['follower_limit_lo'], cfg['follower_limit_hi'])
    bad = [(i, lo, hi) for i, ok, lo, hi in m.check_limits_bijection() if not ok]
    if bad:
        print("[warn] 限位双射不成立（以下关节映射后会超出从臂限位）：")
        for i, lo, hi in bad:
            print(f"  joint{i}: 映射范围 [{lo:+.3f}, {hi:+.3f}]")
    else:
        print("[ok] 限位双射检查通过：主臂全域映射均在从臂限位内")

    if args.dry_run:
        LeaderTeleop(cfg, dry_run=True).run()
        return

    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    tty.setcbreak(fd)
    try:
        LeaderTeleop(cfg, dry_run=False).run()
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


if __name__ == '__main__':
    main()
