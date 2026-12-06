from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Starts the robot's wheel controller, <robot>_controller, the joint state broadcaster and, on the X3 Plus, its
    arm's and gripper's controllers in the running controller manager."""
    robot = LaunchConfiguration("robot")
    spawners = [
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[controller, "--controller-manager", "/controller_manager"],
        )
        for controller in ("joint_state_broadcaster", [robot, "_controller"])
    ]
    # the X3 Plus's arm and gripper
    arm = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["arm_controller", "gripper_controller", "--controller-manager", "/controller_manager"],
        condition=LaunchConfigurationEquals("robot", "rosmaster_x3_plus"),
    )
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="romi_bot", choices=["romi_bot", "rosmaster_x3_plus"]),
        *spawners,
        arm,
    ])
