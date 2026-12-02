import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetLaunchConfiguration
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from nav2_common.launch import RewrittenYaml


def start_pose(context):
    """AMCL's initial pose from the map's start_pose.yaml, where its folder has one, written into amcl_config."""
    start_pose_file = os.path.join(
        get_package_share_directory("romi_bot_mapping"), "maps", LaunchConfiguration("map_name").perform(context),
        "start_pose.yaml",
    )
    if not os.path.exists(start_pose_file):
        return []
    with open(start_pose_file) as file:
        pose = yaml.safe_load(file)
    amcl_config = RewrittenYaml(
        source_file=LaunchConfiguration("amcl_config"),
        param_rewrites={f"amcl.ros__parameters.initial_pose.{key}": str(float(pose[key])) for key in ("x", "y", "yaw")},
        convert_types=True,
    )
    return [SetLaunchConfiguration("amcl_config", amcl_config)]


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
        OpaqueFunction(function=start_pose),
        localization,
    ])
