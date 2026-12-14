#!/usr/bin/env python3
"""
联调驱动器：在 pty 中运行 leader_teleop.py，按计划分阶段发送按键，
全程记录输出到 integration_log.txt。
阶段（保守节奏）：
  t=0s  启动，观察主臂读数
  t=3s  e  主臂使能（刚性保持当前位姿）
  t=6s  p  主臂被动拖动（kp=0+阻尼+重力补偿）——请扶住主臂
  t=9s  E  从臂 C 板使能（保持当前位置，无跳变）
  t=11s f  镜像跟随门（ALIGNING 低速对齐）
  t=21s s  从臂急停（冻结）
  t=22s q  安全退出
"""
import os
import pty
import select
import subprocess
import sys
import time

STAGES = [
    (3.0, 'e', '主臂使能（刚性保持）'),
    (6.0, 'p', '主臂被动拖动（重力补偿生效，请扶住主臂）'),
    (8.0, 'x', '复位从臂急停锁存（通信看门狗）'),
    (9.0, 'E', '从臂 C 板使能'),
    (11.0, 'f', '镜像跟随门启动（ALIGNING，0.15 rad/s 低速对齐）'),
    (21.0, 's', '从臂急停（冻结）'),
    (22.0, 'q', '安全退出（注意：退出后主臂会因失能下垂，请扶住）'),
]

LOG = '/home/ubuntu-24-04/ck/dual_arm_teleop/leader_pc/integration_log.txt'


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

    print("联调开始，各阶段见脚本头注释。按 Ctrl+C 立即中止（会发送优雅退出）")
    announce("启动，观察主臂读数")
    try:
        while proc.poll() is None:
            now = time.time() - start
            # 阶段推进
            if stage_idx < len(STAGES) and now >= STAGES[stage_idx][0]:
                t, key, desc = STAGES[stage_idx]
                stage_idx += 1
                announce(f"t={t:.0f}s 按键 '{key}' —— {desc}")
                os.write(master, key.encode())
            # 转发输出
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
    print(f"\n联调结束，退出码 {proc.returncode}，日志：{LOG}")


if __name__ == '__main__':
    main()
