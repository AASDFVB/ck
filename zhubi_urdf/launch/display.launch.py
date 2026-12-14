"""RViz + 关节滑块（ROS 2）

用法:
    ros2 launch v22_4310_urdf display.launch.py

关节与电机 ID 对应:
    j0_joint → 0x01    j1_joint → 0x02    j2_joint → 0x03
    j3_joint → 0x04    j4_joint → 0x05    j5_joint → 0x06
    j6_joint → 0x07
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = "v22_4310_urdf"


def generate_launch_description():
    share = get_package_share_directory(PKG)
    urdf_path = os.path.join(share, "urdf", "v22_4310_urdf.urdf")

    with open(urdf_path, encoding="utf-8") as f:
        robot_description = f.read()

    use_gui = LaunchConfiguration("use_gui")
    use_rviz = LaunchConfiguration("use_rviz")

    return LaunchDescription([
        DeclareLaunchArgument("use_gui", default_value="true",
                              description="启动关节滑块"),
        DeclareLaunchArgument("use_rviz", default_value="true",
                              description="启动 RViz"),

        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description}],
        ),

        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
            output="screen",
            condition=IfCondition(use_gui),
        ),

        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", os.path.join(share, "config", "display.rviz")],
            condition=IfCondition(use_rviz),
        ),
    ])
