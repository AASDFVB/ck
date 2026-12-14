#!/usr/bin/env python3
"""
映射测试驱动器：跑 leader_teleop，进入 FOLLOWING 后留 60 秒供手拖主臂，
观察从臂镜像跟踪；结束前急停并优雅退出。日志 → mapping_log.txt
时间线：
  t=2s  e  主臂使能（刚性保持）
  t=4s  p  主臂被动拖动（重力补偿）
  t=6s  x  复位从臂急停锁存
  t=7s  E  从臂使能
  t=9s  f  镜像跟随门（ALIGNING → FOLLOWING）
  t=9~69s   ★ 请手拖主臂，从臂应实时镜像 ★
  t=70s s  急停
  t=71s q  退出
"""
import os
import pty
import select
import subprocess
import sys
import time

STAGES = [
    (2.0, 'e', '主臂使能'),
    (4.0, 'p', '主臂被动拖动（请扶住验证重力补偿）'),
    (6.0, 'x', '复位从臂锁存'),
    (7.0, 'E', '从臂使能'),
    (9.0, 'f', '镜像跟随开始 ★ 现在可以拖主臂 ★'),
    (70.0, 's', '急停冻结'),
    (71.0, 'q', '安全退出（退出后主臂失能下垂，请扶住）'),
]

LOG = '/home/ubuntu-24-04/ck/dual_arm_teleop/leader_pc/mapping_log.txt'


def main():
    master, slave = pty.openpty()
    proc = subprocess.Popen(
        ['python3', '-u', 'leader_teleop.py'],
        stdin=slave, stdout=slave, stderr=slave,
        cwd='/home/ubuntu-24-04/ck/dual_arm_teleop/leader_pc',
        close_fds=True)
    os.close(slave)

    logf = open(LOG, 'wb')
    start = time.time()
    stage_idx = 0

    def announce(msg):
        line = f"\n===== [驱动器] {msg} =====\n"
        sys.stdout.write(line)
        sys.stdout.flush()
        logf.write(line.encode())

    print("映射测试开始（全程约 71 秒）。按 Ctrl+C 中止（自动急停+退出）")
    try:
        while proc.poll() is None:
            now = time.time() - start
            if stage_idx < len(STAGES) and now >= STAGES[stage_idx][0]:
                t, key, desc = STAGES[stage_idx]
                stage_idx += 1
                announce(f"t={t:.0f}s 按键 '{key}' —— {desc}")
                os.write(master, key.encode())
            r, _, _ = select.select([master], [], [], 0.2)
            if r:
                try:
                    data = os.read(master, 4096)
                except OSError:
                    break
                if not data:
                    break
                logf.write(data)
                logf.flush()
                sys.stdout.write(data.decode(errors='replace'))
                sys.stdout.flush()
    except KeyboardInterrupt:
        announce("用户中断：发送 'q' 优雅退出")
        try:
            os.write(master, b'q')
        except OSError:
            pass
        time.sleep(1.5)
    finally:
        try:
            proc.terminate()
        except OSError:
            pass
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
        os.close(master)
        logf.close()
    print(f"\n映射测试结束，退出码 {proc.returncode}，日志：{LOG}")


if __name__ == '__main__':
    main()
