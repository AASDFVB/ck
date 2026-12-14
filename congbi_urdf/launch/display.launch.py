from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare("v25_v11_urdf")
    urdf = PathJoinSubstitution([pkg, "urdf", "v25_v11.urdf"])
    rviz_cfg = PathJoinSubstitution([pkg, "config", "display.rviz"])
    gui = LaunchConfiguration("gui")
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": ParameterValue(Command(["xacro ", urdf]), value_type=str)}],
             output="screen"),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui",
             condition=IfCondition(gui), output="screen"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", rviz_cfg], output="screen"),
    ])
