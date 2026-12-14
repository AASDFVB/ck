#!/usr/bin/env python3
"""
主臂重力补偿调试工具（只连主臂，不碰从臂/C 板）

用途：单独验证与微调 7×DM4310 主臂的重力补偿力矩。

用法：
  python3 gravity_tune.py                    # 用 config.yaml 参数启动
  python3 gravity_tune.py --scale 0.5        # 启动时补偿缩放 50%
  python3 gravity_tune.py --no-comp          # 启动时不补偿（纯阻尼，对照用）
  python3 gravity_tune.py --dry-run          # 仿真，不开 CAN

键位（单键，无需回车）：
  1..7     选择要微调的关节
  a/z      选中关节的补偿力矩 -/+ 0.05 N·m（写入 gravity_ff_tau 偏移）
  s/x      选中关节的补偿力矩 -/+ 0.2 N·m
  q/e      选中关节的补偿缩放 -/+ 5%
  g        全局 gravity_scale -/+ 0.1
  d        阻尼 kd 全部 -/+ 20%（判断是"太飘"还是"太沉"）
  p        在【重力补偿】与【纯阻尼（无补偿）】间切换，A/B 对比
  c        打印当前全部参数（可直接抄进 config.yaml）
  h        帮助
  r        重新锚定（失能→使能，回到当前位置）
  Q        退出（先失能再退出，主臂会下垂，请扶住）
"""
import argparse
import math
import select
import sys
import termios
import time
import tty

import yaml

sys.path.insert(0, '.')
import damiao_can
import dm_mit
import gravity_comp
import socketcan_raw
from leader_teleop import find_usb_serial

CFG_PATH = 'config.yaml'


class GravityTuner:
    def __init__(self, cfg, args):
        self.cfg = cfg
        self.n = 7
        self.dry_run = args.dry_run
        self.q = [0.0] * self.n          # 电机角（rad，已减 offset）
        self.q_raw = [0.0] * self.n      # 原始读数
        self.tau_g = [0.0] * self.n      # 重力补偿力矩
        self.tau_cmd = [0.0] * self.n    # 最终下发力矩
        self.running = True
        self.enabled = False
        self.comp_on = not args.no_comp
        self.scale = args.scale if args.scale is not None else cfg.get('gravity_scale', 1.0)
        self.ff = list(cfg.get('gravity_ff_tau', [0.0] * self.n))  # 各关节偏移
        self.kd_scale = 1.0
        self.sel = 0                     # 当前选中的关节
        self.last_can_t = 0.0
        self.last_disp_t = 0.0
        self.fb_ok = [False] * self.n
        self.last_fb_t = [0.0] * self.n
        self.bus = None

        self.offsets = list(cfg.get('leader_q_offset', [0.0] * self.n))
        self.signs = list(cfg.get('leader_urdf_sign', [1] * self.n))
        self.kd_base = list(cfg.get('passive_kd', [0.5] * self.n))
        self.gcomp = None
        if self.comp_on:
            self.gcomp = gravity_comp.build_gravity_comp_auto(
                cfg['gravity_urdf_path'], self.signs, self.scale, self.offsets,
                backend=cfg.get('gravity_backend', 'pinocchio'))

    # ---------- 硬件 ----------
    def open(self):
        if self.dry_run:
            print("[dry-run] 仿真模式：主臂读数用正弦轨迹")
            return
        transport = self.cfg.get('can_transport', 'damiao')
        if transport == 'damiao':
            port = find_usb_serial(0x2E88, 0x4603)
            if port is None:
                raise SystemExit("❌ 未找到达妙 USB-CAN（2e88:4603）")
            self.bus = damiao_can.DamiaoCanBus(port, self.cfg.get('can_bitrate', 1_000_000))
            print(f"[ok] 主臂达妙 USB-CAN {port}")
        else:
            dev = self.cfg.get('can_device', 'can0')
            self.bus = socketcan_raw.CanBus(dev)
            print(f"[ok] 主臂 SocketCAN {dev}")
        time.sleep(0.2)
        for i in range(self.n):
            self.send_mit(i, 0.0, 0.0, 0.0, 0.0)  # 零力矩探测，诱导反馈
        time.sleep(0.3)
        self.drain(0.5)

    def close(self):
        if self.bus is None:
            return
        if self.enabled:
            for i in range(self.n):
                self.bus.send(i + 1, dm_mit.DISABLE_FRAME)
        try:
            self.bus.close()
        except Exception:
            pass

    def send_mit(self, i, pos, vel, kp, kd, tau=0.0):
        if self.dry_run or self.bus is None:
            return
        self.bus.send(i + 1, dm_mit.build_mit(pos, vel, kp, kd, tau))

    def kd(self, i):
        return self.kd_base[i] * self.kd_scale

    def drain(self, dur):
        if self.dry_run:
            # 仿真：缓慢正弦摆动，验证重力力矩随位姿变化
            now = time.monotonic()
            for i in range(self.n):
                ang = 0.5 * math.sin(now * 0.7 + i * 0.9)
                self.q_raw[i] = ang + self.offsets[i]
                self.q[i] = ang
                self.last_fb_t[i] = now
                self.fb_ok[i] = True
            return
        if self.bus is None:
            return
        end = time.time() + dur
        while time.time() < end:
            r = self.bus.recv(timeout_ms=2)
            if r is None:
                continue
            cid, data = r
            i = cid - 0x11
            if 0 <= i < self.n:
                fb = dm_mit.parse_feedback(data)
                self.q_raw[i] = fb['q']
                self.q[i] = fb['q'] - self.offsets[i]
                self.last_fb_t[i] = time.monotonic()
                self.fb_ok[i] = True

    # ---------- 控制 ----------
    def update_gravity(self):
        if self.gcomp is not None and self.comp_on:
            self.tau_g = list(self.gcomp(self.q))
        else:
            self.tau_g = [0.0] * self.n

    def control_step(self):
        now = time.monotonic()
        # 500Hz 控制
        if now - self.last_can_t >= 0.002:
            self.last_can_t = now
            self.update_gravity()
            for i in range(self.n):
                tau = self.tau_g[i] + self.ff[i]
                tau = max(-8.0, min(8.0, tau))  # 安全限幅
                self.tau_cmd[i] = tau
                # 被动模式：kp=0，只有阻尼 + 前馈
                self.send_mit(i, self.q[i], 0.0, 0.0, self.kd(i), tau)

    def enable(self):
        if self.dry_run:
            self.enabled = True
            return
        for i in range(self.n):
            self.bus.send(i + 1, dm_mit.ENABLE_FRAME)
        self.enabled = True

    def disable(self):
        if self.dry_run:
            self.enabled = False
            return
        for i in range(self.n):
            self.bus.send(i + 1, dm_mit.DISABLE_FRAME)
        self.enabled = False

    # ---------- 显示 ----------
    def display(self):
        now = time.monotonic()
        if now - self.last_disp_t < 0.25:
            return
        self.last_disp_t = now
        mode = "重力补偿" if (self.comp_on and self.gcomp) else "纯阻尼(无补偿)"
        print(f"\n[{mode}] scale={self.scale:.2f} kd×{self.kd_scale:.2f} "
              f"选中=j{self.sel}")
        print("      q(rad)    τ_g(N·m)  偏移     最终τ    状态")
        for i in range(self.n):
            mark = '▶' if i == self.sel else ' '
            age = (now - self.last_fb_t[i]) * 1000 if self.fb_ok[i] else 9999
            st = 'ok' if age < 200 else f'超时{age:.0f}ms'
            print(f"{mark}j{i}  {self.q[i]:+8.3f}  {self.tau_g[i]:+8.3f}  "
                  f"{self.ff[i]:+7.3f}  {self.tau_cmd[i]:+8.3f}  {st}")

    # ---------- 按键 ----------
    def handle_key(self, ch):
        if ch.isdigit() and '1' <= ch <= '7':
            self.sel = int(ch) - 1
            print(f"→ 选中 j{self.sel}")
        elif ch == 'a':
            self.ff[self.sel] -= 0.05
            print(f"j{self.sel} 偏移 = {self.ff[self.sel]:+.3f} N·m")
        elif ch == 'z':
            self.ff[self.sel] += 0.05
            print(f"j{self.sel} 偏移 = {self.ff[self.sel]:+.3f} N·m")
        elif ch == 's':
            self.ff[self.sel] -= 0.2
            print(f"j{self.sel} 偏移 = {self.ff[self.sel]:+.3f} N·m")
        elif ch == 'x':
            self.ff[self.sel] += 0.2
            print(f"j{self.sel} 偏移 = {self.ff[self.sel]:+.3f} N·m")
        elif ch == 'q':
            self.scale = max(0.0, round(self.scale - 0.05, 2))
            self.rebuild()
            print(f"全局补偿缩放 = {self.scale:.2f}")
        elif ch == 'e':
            self.scale = min(2.0, round(self.scale + 0.05, 2))
            self.rebuild()
            print(f"全局补偿缩放 = {self.scale:.2f}")
        elif ch == 'k':
            self.kd_scale = max(0.2, round(self.kd_scale - 0.2, 2))
            print(f"阻尼缩放 = {self.kd_scale:.2f}")
        elif ch == 'l':
            self.kd_scale = min(3.0, round(self.kd_scale + 0.2, 2))
            print(f"阻尼缩放 = {self.kd_scale:.2f}")
        elif ch == 'p':
            self.comp_on = not self.comp_on
            print(f"→ 切换为 {'重力补偿' if self.comp_on else '纯阻尼(无补偿)'}"
                  "（对比手感）")
        elif ch == 'c':
            self.print_config()
        elif ch == 'h':
            print(__doc__)
        elif ch == 'r':
            self.disable()
            time.sleep(0.1)
            self.enable()
            print("[ok] 重新使能")
        elif ch in ('Q', '\x03'):
            self.running = False

    def rebuild(self):
        if self.comp_on:
            self.gcomp = gravity_comp.build_gravity_comp_auto(
                self.cfg['gravity_urdf_path'], self.signs, self.scale, self.offsets)

    def print_config(self):
        print("\n# 复制以下内容到 config.yaml：")
        print(f"gravity_scale: {self.scale:.2f}")
        print("gravity_ff_tau: [" +
              ', '.join(f'{v:.2f}' for v in self.ff) + "]")
        print(f"passive_kd: [" +
              ', '.join(f'{v * self.kd_scale:.2f}' for v in self.kd_base) + "]")
        print()

    # ---------- 主循环 ----------
    def run(self):
        self.open()
        fd = sys.stdin.fileno()
        old = termios.tcgetattr(fd)
        try:
            tty.setcbreak(fd)
            self.enable()
            print("[ok] 主臂已使能（被动模式，请扶住！）")
            while self.running:
                self.control_step()
                self.drain(0.001)
                if select.select([sys.stdin], [], [], 0)[0]:
                    ch = sys.stdin.read(1)
                    self.handle_key(ch)
                self.display()
        finally:
            print("\n[退出] 主臂失能——会下垂，请扶住！")
            self.disable()
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
            time.sleep(0.2)
            self.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--scale', type=float, default=None, help='初始补偿缩放')
    ap.add_argument('--no-comp', action='store_true', help='启动时不补偿')
    ap.add_argument('--dry-run', action='store_true', help='仿真，不开 CAN')
    args = ap.parse_args()

    with open(CFG_PATH, encoding='utf-8') as f:
        cfg = yaml.safe_load(f)
    GravityTuner(cfg, args).run()


if __name__ == '__main__':
    main()
