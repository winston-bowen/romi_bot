import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """The real robot's controller manager, model and IMU, all reaching the program on the BeagleBone Blue."""
    # The board is reached at a different address from each computer that may
    # command it: over the robot's USB network from the Raspberry Pi, which is
    # the default, and over the local network from any other.
    board_address = LaunchConfiguration("board_address")

    robot_description = ParameterValue(
        Command([
            "xacro ",
            os.path.join(get_package_share_directory("romi_bot_description"), "urdf", "romi_bot.urdf.xacro"),
            " is_sim:=false",
            " board_address:=", board_address,
        ]),
        value_type=str,
    )
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description}],
    )
    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            {"robot_description": robot_description, "use_sim_time": False},
            os.path.join(get_package_share_directory("romi_bot_controller"), "config", "romi_bot_controllers.yaml"),
        ],
    )
    imu_publisher = Node(
        package="romi_bot_firmware",
        executable="beagle_bone_blue_imu_publisher",
        parameters=[{"board_address": board_address}],
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            "board_address",
            default_value="192.168.6.2",
            description="IPv4 address of the BeagleBone Blue as this computer reaches it",
        ),
        robot_state_publisher,
        controller_manager,
        imu_publisher,
    ])
