import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution


def generate_launch_description():
    """nav2_bringup's own localization launch (map_server and AMCL), with our map and parameters."""
    map_path = PathJoinSubstitution(
        [get_package_share_directory("romi_bot_mapping"), "maps", LaunchConfiguration("map_name"), "map.yaml"]
    )
    localization = IncludeLaunchDescription(
        os.path.join(get_package_share_directory("nav2_bringup"), "launch", "localization_launch.py"),
        launch_arguments={
            "map": map_path,
            "params_file": LaunchConfiguration("amcl_config"),
            "use_sim_time": LaunchConfiguration("use_sim_time"),
        }.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument(
            "map_name", default_value="small_house", description="A folder of romi_bot_mapping/maps"
        ),
        DeclareLaunchArgument(
            "amcl_config",
            default_value=os.path.join(get_package_share_directory("romi_bot_localization"), "config", "amcl.yaml"),
            description="Path of the file with AMCL's parameters",
        ),
        localization,
    ])
