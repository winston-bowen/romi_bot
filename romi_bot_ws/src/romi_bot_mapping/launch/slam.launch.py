import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """slam_toolbox's own online_async launch, with our parameters."""
    slam_config = LaunchConfiguration("slam_config")
    slam = IncludeLaunchDescription(
        os.path.join(get_package_share_directory("slam_toolbox"), "launch", "online_async_launch.py"),
        launch_arguments={
            "slam_params_file": slam_config,
            "use_sim_time": LaunchConfiguration("use_sim_time"),
        }.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument(
            "slam_config",
            default_value=os.path.join(get_package_share_directory("romi_bot_mapping"), "config", "slam_toolbox.yaml"),
            description="Path of the file with slam_toolbox's parameters",
        ),
        slam,
    ])
