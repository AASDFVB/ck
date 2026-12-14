#!/usr/bin/env python3
"""
真机角度可视化：读主臂 7 个 DM4310 的实时角度 → 发布 /joint_states → RViz 显示

用法：
  # 终端 1：启动 URDF 模型显示
  ros2 launch v22_4310_urdf display.launch.py
  # （或手动：robot_state_publisher + rviz2）

  # 终端 2：本节点
  python3 leader_joint_state_publisher.py

发布的话题：
  /joint_states  (sensor_msgs/JointState)  ← RViz 用它驱动模型

安全：本节点【不发任何使能/力矩帧】，只发零力矩探测帧读反馈，
     电机即使原本是使能状态也不会被影响（但会收到 MIT 帧，注意！
     实际上 MIT 帧会激活电机 —— 所以本节点要求电机处于失能状态运行）。

⚠️ 重要：由于 MIT 帧会让电机进入使能态，本节点在运行时会持续发送
   零力矩帧（kp=0,kd=0,tau=0），电机会变成"使能但零输出"状态。
   退出时会发 DISABLE。若只想看不动，可加 --passive-listen（不发帧、
   但电机失能时不回话，收不到数据）。
"""
import argparse
import sys
import time

import yaml

sys.path.insert(0, '.')
import damiao_can
import dm_mit
import socketcan_raw
from leader_teleop import find_usb_serial

JOINT_NAMES = ['j0_joint', 'j1_joint', 'j2_joint', 'j3_joint',
               'j4_joint', 'j5_joint', 'j6_joint']


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', default='config.yaml')
    ap.add_argument('--hz', type=float, default=50.0, help='发布频率')
    ap.add_argument('--sign', action='store_true',
                    help='应用 leader_urdf_sign（RViz 显示 URDF 角度）')
    args = ap.parse_args()

    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState

    cfg = yaml.safe_load(open(args.config, encoding='utf-8'))

    # ---- CAN ----
    transport = cfg.get('can_transport', 'damiao')
    if transport == 'damiao':
        port = find_usb_serial(0x2E88, 0x4603)
        if port is None:
            print("❌ 未找到达妙 USB-CAN")
            return 1
        bus = damiao_can.DamiaoCanBus(port, cfg.get('can_bitrate', 1_000_000))
        print(f"[ok] USB-CAN {port}")
    else:
        bus = socketcan_raw.CanBus(cfg.get('can_device', 'can0'))

    offsets = cfg.get('leader_q_offset', [0.0] * 7)
    signs = cfg.get('leader_urdf_sign', [1] * 7)
    q = [0.0] * 7
    got = [False] * 7

    rclpy.init()
    node = Node('leader_joint_state_publisher')
    pub = node.create_publisher(JointState, '/joint_states_real', 10)
    node.get_logger().info('发布 /joint_states_real，频率 %.0f Hz' % args.hz)

    period = 1.0 / args.hz
    last_pub = 0.0
    try:
        while rclpy.ok():
            # 发零力矩探测帧（诱导反馈）
            for i in range(7):
                bus.send(i + 1, dm_mit.build_mit(0, 0, 0, 0, 0))
            # 收反馈
            t_end = time.monotonic() + period
            while time.monotonic() < t_end:
                r = bus.recv(timeout_ms=2)
                if r is None:
                    continue
                i = r[0] - 0x11
                if 0 <= i < 7:
                    q[i] = dm_mit.parse_feedback(r[1])['q']
                    got[i] = True

            now = time.monotonic()
            if now - last_pub < period:
                continue
            last_pub = now

            msg = JointState()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.name = list(JOINT_NAMES)
            positions = []
            for i in range(7):
                # 电机读数 → URDF 关节角
                if True:  # 始终应用 sign，让 RViz 显示 URDF 角度
                    positions.append(signs[i] * (q[i] + offsets[i]))
                else:
                    # 仅显示电机原始读数（相对设零位置）
                    positions.append(q[i])
            msg.position = positions
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0)
    except KeyboardInterrupt:
        node.get_logger().info('中断，失能电机…')
    finally:
        # 安全失能
        time.sleep(0.5)
        ser = getattr(bus, 'ser', None)
        for _ in range(2):
            for i in range(7):
                try:
                    bus.send(i + 1, dm_mit.DISABLE_FRAME)
                    if ser is not None:
                        ser.flush()
                except Exception:
                    pass
            time.sleep(0.1)
        try:
            bus.close()
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()
        print("已退出，电机已失能")
    return 0


if __name__ == '__main__':
    sys.exit(main())
