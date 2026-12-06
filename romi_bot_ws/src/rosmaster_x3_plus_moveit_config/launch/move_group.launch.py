import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def moveit_config(is_sim):
    """The X3 Plus's MoveIt configuration: its model (the simulation's, where the gripper is rigid, with is_sim),
    the arm group, pick_ik, OMPL, and the arm_controller to run plans on."""
    return (
        MoveItConfigsBuilder("rosmaster_x3_plus", package_name="rosmaster_x3_plus_moveit_config")
        .robot_description(
            file_path=os.path.join(get_package_share_directory("rosmaster_x3_plus_description"), "urdf",
                                   "rosmaster_x3_plus.urdf.xacro"),
            mappings={"is_sim": is_sim, "cameras": "false"},
        )
        .robot_description_semantic(file_path="config/rosmaster_x3_plus.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )


def nodes(context):
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"
    config = moveit_config("true" if use_sim_time else "false")
    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[config.to_dict(), {"use_sim_time": use_sim_time, "publish_robot_description_semantic": True}],
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        output="log",
        arguments=["-d", os.path.join(get_package_share_directory("rosmaster_x3_plus_moveit_config"), "config",
                                      "moveit.rviz")],
        parameters=[config.robot_description, config.robot_description_semantic, config.robot_description_kinematics,
                    config.planning_pipelines, config.joint_limits, {"use_sim_time": use_sim_time}],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )
    processes = [move_group, rviz]
    vision = not use_sim_time or LaunchConfiguration("camera_pickup").perform(context) == "true"
    if vision:
        processes.append(Node(package="rosmaster_x3_plus_moveit_config", executable="parcel_detector.py",
                              parameters=[LaunchConfiguration("perception_config"), {"use_sim_time": use_sim_time}], output="screen"))
    processes.append(Node(
        package="rosmaster_x3_plus_moveit_config", executable="parcel_manipulator.py",
        parameters=[LaunchConfiguration("perception_config"), {"use_sim_time": use_sim_time, "camera_pickup": vision}],
        output="screen"))
    return processes


def generate_launch_description():
    """MoveIt's move_group for the X3 Plus's arm, with the robot and its controllers already running."""
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("camera_pickup", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("perception_config", default_value=os.path.join(
            get_package_share_directory("rosmaster_x3_plus_moveit_config"), "config", "parcel_perception.yaml")),
        DeclareLaunchArgument("rviz", default_value="false", description="RViz with MoveIt's motion planning"),
        OpaqueFunction(function=nodes),
    ])
