import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """The real X3 Plus's controller manager, model and IMU, all reaching the program on its driver board."""
    robot_description = ParameterValue(
        Command([
            "xacro ",
            os.path.join(get_package_share_directory("rosmaster_x3_plus_description"), "urdf",
                         "rosmaster_x3_plus.urdf.xacro"),
            " is_sim:=false",
            " cameras:=false",
            " serial_port:=", LaunchConfiguration("serial_port"),
            " arm_counts_per_second:=", LaunchConfiguration("arm_counts_per_second"),
            " battery_cells:=", LaunchConfiguration("battery_cells"),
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
            os.path.join(get_package_share_directory("romi_bot_controller"), "config",
                         "rosmaster_x3_plus_controllers.yaml"),
        ],
        output="screen",
    )
    return LaunchDescription([
        DeclareLaunchArgument("serial_port", default_value="/dev/x3_board",
                              description="The driver board's USB serial port"),
        DeclareLaunchArgument("arm_counts_per_second", default_value="120",
                              description="The fastest the board moves an arm servo, counts/s (about 12 a "
                                          "degree); the board caps it at 300"),
        DeclareLaunchArgument("battery_cells", default_value="4", choices=["3", "4"],
                              description="The LiPo pack's cells, for the board's low-battery alarm"),
        DeclareLaunchArgument("voice", default_value="true", choices=["true", "false"],
                              description="Spoken alerts (battery low) on Yahboom's voice module"),
        DeclareLaunchArgument("voice_port", default_value="/dev/x3_voice",
                              description="The voice module's USB serial port"),
        DeclareLaunchArgument("battery_low_phrase", default_value="139",
                              description="The voice module's phrase ID for battery low (139 = 0x8B: a phrase "
                                          "added to its firmware; the factory firmware has none)"),
        Node(
            package="rosmaster_x3_plus_firmware", executable="voice_alerts.py", name="voice_alerts",
            parameters=[{"port": LaunchConfiguration("voice_port"),
                         "battery_low_phrase": ParameterValue(LaunchConfiguration("battery_low_phrase"),
                                                              value_type=int)}],
            condition=IfCondition(LaunchConfiguration("voice")),
            output="screen",
        ),
        DeclareLaunchArgument("imu_orientation", default_value="true"),
        Node(
            package="imu_filter_madgwick", executable="imu_filter_madgwick_node",
            name="imu_orientation_filter",
            parameters=[{"use_mag": False, "publish_tf": False, "world_frame": "enu"}],
            remappings=[("imu/data_raw", "/imu/out"), ("imu/data", "/imu/filtered")],
            condition=IfCondition(LaunchConfiguration("imu_orientation")),
        ),
        robot_state_publisher,
        controller_manager,
        # the board's IMU on /imu/out, where the EKF takes it (and Gazebo publishes it in simulation)
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["imu_sensor_broadcaster", "--controller-manager", "/controller_manager",
                       "--controller-ros-args", "-r ~/imu:=/imu/out"],
        ),
    ])
