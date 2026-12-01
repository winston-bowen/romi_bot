import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Joystick driving, and the mux that picks between joystick, keyboard and navigation."""
    config = os.path.join(get_package_share_directory("romi_bot_controller"), "config")
    use_sim_time = LaunchConfiguration("use_sim_time")

    joy_node = Node(
        package="joy",
        executable="joy_node",
        name="joy_node",
        parameters=[os.path.join(config, "teleop_twist_joy.yaml"), {"use_sim_time": use_sim_time}],
    )
    teleop_twist_joy = Node(
        package="teleop_twist_joy",
        executable="teleop_node",
        name="teleop_twist_joy_node",
        parameters=[os.path.join(config, "teleop_twist_joy.yaml"), {"use_sim_time": use_sim_time}],
        remappings=[("cmd_vel", "joy_vel")],
    )
    twist_mux = Node(
        package="twist_mux",
        executable="twist_mux",
        name="twist_mux",
        parameters=[os.path.join(config, "twist_mux.yaml"), {"use_sim_time": use_sim_time}],
        remappings=[("cmd_vel_out", "romi_bot_controller/cmd_vel")],
    )
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        joy_node,
        teleop_twist_joy,
        twist_mux,
    ])
