import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import AndSubstitution, LaunchConfiguration, NotSubstitution
from launch_ros.actions import Node


def package_launch(package, launch_file, arguments=None, condition=None):
    return IncludeLaunchDescription(
        os.path.join(get_package_share_directory(package), "launch", launch_file),
        launch_arguments=(arguments or {}).items(),
        condition=condition,
    )


def rviz(config, condition):
    return Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", os.path.join(get_package_share_directory("romi_bot_description"), "rviz", config)],
        parameters=[{"use_sim_time": True}],
        output="screen",
        condition=condition,
    )


def generate_launch_description():
    """The robot in Gazebo: driving, the EKF, and AMCL in a map or slam_toolbox making one, with RViz."""
    visual_slam, use_slam = LaunchConfiguration("visual_slam"), LaunchConfiguration("use_slam")
    # visual_slam's RTAB-Map takes the place of both AMCL and slam_toolbox
    lidar_mapping = IfCondition(AndSubstitution(NotSubstitution(visual_slam), use_slam))
    amcl = IfCondition(AndSubstitution(NotSubstitution(visual_slam), NotSubstitution(use_slam)))
    robot = LaunchConfiguration("robot")
    sim_time = {"use_sim_time": "true"}

    gazebo = package_launch(
        "romi_bot_description", "gazebo.launch.py",
        {"world_name": LaunchConfiguration("world_name"), "gui": LaunchConfiguration("gui"), "robot": robot},
    )
    # once Gazebo has loaded its world and the robot
    after_gazebo = TimerAction(period=20.0, actions=[
        package_launch("romi_bot_controller", "controller.launch.py", {"robot": robot}),
        package_launch("romi_bot_controller", "teleop.launch.py", {**sim_time, "robot": robot}),
        package_launch("romi_bot_localization", "local_localization.launch.py", {**sim_time, "robot": robot}),
        package_launch("romi_bot_localization", "global_localization.launch.py", {**sim_time, "robot": robot},
                       amcl),
        package_launch("romi_bot_mapping", "slam.launch.py", sim_time, lidar_mapping),
        rviz("mapping.rviz", amcl),
        rviz("slam.rviz", lidar_mapping),
        rviz("visual_slam.rviz", IfCondition(visual_slam)),
    ])
    return LaunchDescription([
        DeclareLaunchArgument("visual_slam", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("stereo_odometry", default_value="off", choices=["off", "observe", "fuse"]),
        DeclareLaunchArgument("use_slam", default_value="false",
                              description="true: make a map with slam_toolbox; false: AMCL in map_name's map"),
        DeclareLaunchArgument("world_name", default_value="small_house",
                              description="Gazebo world file name without its .world suffix"),
        DeclareLaunchArgument("gui", default_value="true", description="Start Gazebo's window"),
        DeclareLaunchArgument("robot", default_value="romi_bot", choices=["romi_bot", "rosmaster_x3_plus"],
                              description="Which robot to simulate"),
        gazebo,
        after_gazebo,
    ])
