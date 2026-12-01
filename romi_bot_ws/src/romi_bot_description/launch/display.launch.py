from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.conditions import UnlessCondition
import os
from ament_index_python.packages import get_package_share_directory
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command, LaunchConfiguration


def generate_launch_description():
    
    model_arg = DeclareLaunchArgument(
        name="model",
        default_value=os.path.join(get_package_share_directory("romi_bot_description"), "urdf", "romi_bot.urdf.xacro"),
        description="Absolute path to robot URDF file"
    )

    use_remote_robot_arg = DeclareLaunchArgument(
        name="use_remote_robot",
        default_value="false",
        description="Use robot_description, joint states, and TF from a remote robot",
    )
    
    robot_description = ParameterValue(Command(["xacro ", LaunchConfiguration("model")]), value_type=str)
    
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description}],
        condition=UnlessCondition(LaunchConfiguration("use_remote_robot")),
    )
    
    joint_state_publisher_gui = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        condition=UnlessCondition(LaunchConfiguration("use_remote_robot")),
    )
    
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        additional_env={
            "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp",
            "ROS_AUTOMATIC_DISCOVERY_RANGE": "SUBNET",
        },
        arguments=["-d", os.path.join(get_package_share_directory("romi_bot_description"), "rviz", "display.rviz")]
    )
    
    return LaunchDescription([
        model_arg,
        use_remote_robot_arg,
        robot_state_publisher,
        joint_state_publisher_gui,
        rviz_node
    ])
