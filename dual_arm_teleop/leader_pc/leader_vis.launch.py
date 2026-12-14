"""主臂真机角度 RViz 可视化 launch

用法:
    source /opt/ros/jazzy/setup.bash
    ros2 launch /home/ubuntu-24-04/ck/dual_arm_teleop/leader_pc/leader_vis.launch.py

它会启动:
  1. robot_state_publisher（加载 zhubi1_2_urdf，mesh 路径已替换为 file://）
  2. RViz2（预配置 RobotModel 显示）
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

URDF_SRC = '/home/ubuntu-24-04/ck/zhubi1_2_urdf/urdf/zhubi1_2_urdf.urdf'
MESH_ROOT = '/home/ubuntu-24-04/ck/zhubi1_2_urdf'
TMP_URDF = '/tmp/leader_vis_resolved.urdf'
RVIZ_CFG = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                        'leader_vis.rviz')


def _prepare_urdf():
    """把 package:// 换成 file:// 并写出临时文件（robot_state_publisher 读文件）"""
    with open(URDF_SRC, encoding='utf-8') as f:
        txt = f.read()
    txt = txt.replace('package://zhubi1_2_urdf', 'file://' + MESH_ROOT)
    with open(TMP_URDF, 'w', encoding='utf-8') as f:
        f.write(txt)


def generate_launch_description():
    _prepare_urdf()
    with open(TMP_URDF, encoding='utf-8') as f:
        robot_description = f.read()

    rviz_args = ['-d', RVIZ_CFG] if os.path.exists(RVIZ_CFG) else []

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description,
                         'use_sim_time': False}],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=rviz_args,
        ),
    ])
