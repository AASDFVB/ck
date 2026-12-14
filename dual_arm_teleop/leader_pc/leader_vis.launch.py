"""主臂真机角度 RViz 可视化 launch（真机数据优先，滑块兜底）

用法:
    source /opt/ros/jazzy/setup.bash
    ros2 launch /home/ubuntu-24-04/ck/dual_arm_teleop/leader_pc/leader_vis.launch.py
    ros2 launch ...leader_vis.launch.py gui:=true   # 额外启动关节滑块

它会启动:
  1. robot_state_publisher（加载 URDF，mesh 路径替换为 file://）
  2. RViz2（预配置 RobotModel 显示）
  3. （可选 gui:=true）joint_state_publisher_gui 滑块 → /joint_states_gui

数据源仲裁（由 joint_state_bridge.py 完成，另开终端启动）：
  真机 /joint_states_real（最近0.5s有数据）优先，否则回退滑块 /joint_states_gui
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

URDF_SRC = '/home/ubuntu-24-04/ck/V3.2_4310_URDF/V3.2_4310_URDF/urdf/V3.2_4310_URDF.urdf'
MESH_ROOT = '/home/ubuntu-24-04/ck/V3.2_4310_URDF/V3.2_4310_URDF'
TMP_URDF = '/tmp/leader_vis_resolved.urdf'
RVIZ_CFG = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                        'leader_vis.rviz')


def _prepare_urdf():
    """把 package:// 换成 file:// 并写出临时文件（robot_state_publisher 读文件）"""
    with open(URDF_SRC, encoding='utf-8') as f:
        txt = f.read()
    txt = txt.replace('package://V3.2_4310_URDF', 'file://' + MESH_ROOT)
    with open(TMP_URDF, 'w', encoding='utf-8') as f:
        f.write(txt)


def generate_launch_description():
    _prepare_urdf()
    with open(TMP_URDF, encoding='utf-8') as f:
        robot_description = f.read()

    rviz_args = ['-d', RVIZ_CFG] if os.path.exists(RVIZ_CFG) else []
    gui = LaunchConfiguration('gui')

    return LaunchDescription([
        DeclareLaunchArgument(
            'gui', default_value='false',
            description='true = 启动关节滑块 GUI（发布到 /joint_states_gui，'
                        '需配合 joint_state_bridge.py 仲裁真机/滑块）'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description,
                         'use_sim_time': False}],
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            output='screen',
            condition=IfCondition(gui),
            remappings=[('/joint_states', '/joint_states_gui')],
            parameters=[{'rate': 30.0}],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=rviz_args,
        ),
    ])
