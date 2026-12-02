import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction


def generate_launch_description():
    real_robot = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("romi_bot_bringup"),
            "launch",
            "real_robot.launch.py",
        ),
    )

    navigation = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("romi_bot_navigation"),
            "launch",
            "navigation.launch.py",
        ),
        launch_arguments={"use_sim_time": "false"}.items(),
    )

    return LaunchDescription(
        [
            real_robot,
            # localization comes up 20 seconds into the real robot's launch;
            # nav2 needs its map and the robot's place in it
            TimerAction(period=30.0, actions=[navigation]),
        ]
    )
