#!/usr/bin/env python3
"""joint_states 仲裁桥：真机数据优先，无真机时用滑块。"""
import sys
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

REAL_TIMEOUT = 0.5


class Bridge(Node):
    def __init__(self):
        super().__init__('joint_state_bridge')
        self.last_real = 0.0
        self.last_gui = 0.0
        self.real_msg = None
        self.gui_msg = None
        self.using = 'none'
        self.create_subscription(JointState, '/joint_states_real', self.on_real, 10)
        self.create_subscription(JointState, '/joint_states_gui', self.on_gui, 10)
        self.pub = self.create_publisher(JointState, '/joint_states', 10)
        self.create_timer(0.02, self.publish)
        self.get_logger().info('桥接：真机优先，超时%.1fs回退滑块' % REAL_TIMEOUT)

    def on_real(self, msg):
        self.real_msg = msg
        self.last_real = time.monotonic()

    def on_gui(self, msg):
        self.gui_msg = msg
        self.last_gui = time.monotonic()

    def publish(self):
        now = time.monotonic()
        src = None
        if self.real_msg is not None and now - self.last_real < REAL_TIMEOUT:
            src, name = self.real_msg, 'real'
        elif self.gui_msg is not None and now - self.last_gui < REAL_TIMEOUT:
            src, name = self.gui_msg, 'gui'
        if src is None:
            return
        if name != self.using:
            self.using = name
            self.get_logger().info('数据源切换 → %s' % name)
        self.pub.publish(src)


def main():
    rclpy.init()
    node = Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
