from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """Starts the wheel controller and the joint state broadcaster in the running controller manager."""
    spawners = [
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[controller, "--controller-manager", "/controller_manager"],
        )
        for controller in ("joint_state_broadcaster", "romi_bot_controller")
    ]
    return LaunchDescription(spawners)
