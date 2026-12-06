import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetLaunchConfiguration
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import RewrittenYaml

# nav2's parameters that differ from nav2_params.yaml's (the Romi's), by robot: the X3 Plus reaches 0.2 m from its
# centre, wheels included
ROBOT_PARAMETERS = {"rosmaster_x3_plus": {
    "local_costmap.local_costmap.ros__parameters.robot_radius": "0.2",
    "global_costmap.global_costmap.ros__parameters.robot_radius": "0.2",
}}


def robot_parameters(context):
    """The robot's own nav2 parameters, written into nav2_config."""
    rewrites = ROBOT_PARAMETERS.get(LaunchConfiguration("robot").perform(context), {})
    if not rewrites:
        return []
    return [SetLaunchConfiguration("nav2_config", RewrittenYaml(
        source_file=LaunchConfiguration("nav2_config"), param_rewrites=rewrites, convert_types=True))]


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
        DeclareLaunchArgument("robot", default_value="romi_bot", choices=["romi_bot", "rosmaster_x3_plus"]),
        OpaqueFunction(function=robot_parameters),
        navigation,
    ])
