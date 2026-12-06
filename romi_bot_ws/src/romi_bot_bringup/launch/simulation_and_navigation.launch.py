import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression


def generate_launch_description():
    real_time_factor_arg = DeclareLaunchArgument(
        "real_time_factor",
        default_value="1.0",
        description="How many times faster than real time Gazebo runs, as far as the computer keeps up; "
                    "nav2 follows Gazebo's clock",
    )
    real_time_factor = LaunchConfiguration("real_time_factor")

    simulated_robot = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("romi_bot_bringup"),
            "launch",
            "simulated_robot.launch.py",
        ),
    )

    # Gazebo's world takes a few seconds to load: ask it its name, then its
    # physics for the new rate, until it answers.
    speed_up = ExecuteProcess(
        cmd=[
            "bash", "-c",
            [
                "for attempt in $(seq 60); do "
                "world=$(gz service -s /gazebo/worlds --reqtype gz.msgs.Empty --reptype gz.msgs.StringMsg_V "
                "--timeout 2000 --req '' | grep -o -m1 'data: \"[^\"]*\"' | cut -d'\"' -f2); "
                "[ -n \"$world\" ] && gz service -s /world/$world/set_physics --reqtype gz.msgs.Physics "
                "--reptype gz.msgs.Boolean --timeout 2000 --req 'real_time_factor: ", real_time_factor, "' "
                "| grep -q 'data: true' && echo \"Gazebo runs at up to ", real_time_factor, "x real time\" && exit 0; "
                "sleep 1; done; echo 'Gazebo did not take the real-time factor'; exit 1",
            ],
        ],
        output="screen",
        condition=IfCondition(PythonExpression([real_time_factor, " != 1.0"])),
    )

    navigation = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("romi_bot_navigation"),
            "launch",
            "navigation.launch.py",
        ),
        launch_arguments={"use_sim_time": "true"}.items(),
    )

    return LaunchDescription(
        [
            real_time_factor_arg,
            DeclareLaunchArgument("robot", default_value="romi_bot", choices=["romi_bot", "rosmaster_x3_plus"],
                                  description="Which robot to simulate"),
            simulated_robot,
            speed_up,
            # localization comes up 20 seconds into the simulated robot's
            # launch; nav2 needs its map and the robot's place in it
            TimerAction(period=30.0, actions=[navigation]),
        ]
    )
