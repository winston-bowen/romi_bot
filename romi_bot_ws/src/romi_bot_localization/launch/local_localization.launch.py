import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def ekf(context):
    """ekf.yaml, then the robot's ekf_<robot>.yaml where there is one (the Romi's are ekf.yaml's)."""
    config = os.path.join(get_package_share_directory("romi_bot_localization"), "config")
    robot_config = os.path.join(config, f"ekf_{LaunchConfiguration('robot').perform(context)}.yaml")
    visual = {}
    if LaunchConfiguration("stereo_odometry").perform(context) == "fuse":
        visual = {"odom1": "/visual_odometry", "odom1_queue_size": 5,
                  "odom1_config": [False]*6 + [True, True, False, False, False, True] + [False]*3}
    return [Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[
            os.path.join(config, "ekf.yaml"),
            *([robot_config] if os.path.exists(robot_config) else []),
            visual,
            {"use_sim_time": LaunchConfiguration("use_sim_time")},
        ],
    )]


def generate_launch_description():
    """robot_localization's EKF: odom -> base_footprint from the wheels and the IMU."""
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("robot", default_value="romi_bot", choices=["romi_bot", "rosmaster_x3_plus"]),
        IncludeLaunchDescription(os.path.join(get_package_share_directory("romi_bot_localization"),
                                              "launch", "vision.launch.py")),
        OpaqueFunction(function=ekf),
    ])
