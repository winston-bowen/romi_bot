import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """nav2_bringup's own navigation launch, with our parameters and its default behavior trees."""
    navigation = IncludeLaunchDescription(
        os.path.join(get_package_share_directory("nav2_bringup"), "launch", "navigation_launch.py"),
        launch_arguments={
            "params_file": LaunchConfiguration("nav2_config"),
            "use_sim_time": LaunchConfiguration("use_sim_time"),
        }.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument(
            "nav2_config",
            default_value=os.path.join(get_package_share_directory("romi_bot_navigation"), "config", "nav2_params.yaml"),
            description="Path of the file with nav2's parameters",
        ),
        navigation,
    ])
