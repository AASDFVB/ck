#!/usr/bin/env python3
"""
简单关节滑块（tkinter），发布 /joint_states_gui。
替代有反复配置问题的 joint_state_publisher_gui。

用法：
  python3 joint_slider.py
"""
import sys
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

JOINTS = ['j0_joint', 'j1_joint', 'j2_joint', 'j3_joint',
          'j4_joint', 'j5_joint', 'j6_joint']
LIMITS = [(-6.28, 6.28)] * 7   # 与 URDF 限位一致（可改）


class SliderNode(Node):
    def __init__(self):
        super().__init__('joint_slider')
        self.pub = self.create_publisher(JointState, '/joint_states_gui', 10)
        self.pos = [0.0] * 7
        self.create_timer(0.05, self.publish)  # 20 Hz

    def publish(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(JOINTS)
        msg.position = list(self.pos)
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = SliderNode()

    root = tk.Tk()
    root.title('关节滑块（发布 /joint_states_gui）')
    root.geometry('420x380')

    sliders = []

    def make_slider(i, name, lo, hi):
        frame = tk.Frame(root)
        frame.pack(fill='x', padx=10, pady=3)
        tk.Label(frame, text=name, width=10, anchor='w').pack(side='left')

        def on_change(val):
            node.pos[i] = float(val)

        s = ttk.Scale(frame, from_=lo, to=hi, orient='horizontal',
                      length=260, command=on_change, value=0.0)
        s.pack(side='left', padx=5)
        val_label = tk.Label(frame, text='0.00', width=7, anchor='e')
        val_label.pack(side='left')

        def update_label(event=None):
            val_label.config(text=f'{float(s.get()):+.2f}')
            node.pos[i] = float(s.get())
        s.bind('<Motion>', update_label)
        sliders.append(s)

    for i, name in enumerate(JOINTS):
        make_slider(i, name, LIMITS[i][0], LIMITS[i][1])

    def reset():
        for s in sliders:
            s.set(0.0)
        node.pos = [0.0] * 7
    tk.Button(root, text='全部归零', command=reset).pack(pady=5)

    # 交替执行 tkinter 和 rclpy
    def spin():
        rclpy.spin_once(node, timeout_sec=0.01)
        root.after(10, spin)

    root.after(10, spin)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
