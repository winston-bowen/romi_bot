import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    """Joystick and keyboard driving, and the mux that picks between joystick, keyboard and navigation."""
    config = os.path.join(get_package_share_directory("romi_bot_controller"), "config")
    use_sim_time = LaunchConfiguration("use_sim_time")
    # where each robot's wheel controller takes its velocity
    controller_input = PythonExpression([
        "{'romi_bot': 'romi_bot_controller/cmd_vel', 'rosmaster_x3_plus': 'rosmaster_x3_plus_controller/reference'}['",
        LaunchConfiguration("robot"), "']"])

    joy_node = Node(
        package="joy",
        executable="joy_node",
        name="joy_node",
        parameters=[os.path.join(config, "teleop_twist_joy.yaml"), {"use_sim_time": use_sim_time}],
    )
    teleop_twist_joy = Node(
        package="teleop_twist_joy",
        executable="teleop_node",
        name="teleop_twist_joy_node",
        parameters=[os.path.join(config, "teleop_twist_joy.yaml"), {"use_sim_time": use_sim_time}],
        remappings=[("cmd_vel", "joy_vel")],
    )
    # Reads keys from a small "Keyboard teleop" window where there is a display, and from the terminal that runs
    # ros2 launch; publishes to the mux's keyboard input (below the joystick). ros_romi_bot's keyboard teleop.
    keyboard_teleop = Node(
        package="romi_bot_controller",
        executable="keyboard_teleop.py",
        name="keyboard_teleop",
        output="screen",
        parameters=[os.path.join(config, "keyboard_teleop.yaml"), {
            "use_sim_time": use_sim_time,
            # the X3 Plus's arm, gripper and LEDs too
            "arm": PythonExpression(["'", LaunchConfiguration("robot"), "' == 'rosmaster_x3_plus'"]),
            "leds": PythonExpression(["'", LaunchConfiguration("robot"), "' == 'rosmaster_x3_plus'"]),
            "buzzer": PythonExpression(["'", LaunchConfiguration("robot"), "' == 'rosmaster_x3_plus'"]),
            "oled": PythonExpression(["'", LaunchConfiguration("robot"), "' == 'rosmaster_x3_plus'"]),
        }],
        remappings=[("cmd_vel", "key_vel")],
        condition=IfCondition(LaunchConfiguration("use_keyboard")),
    )
    twist_mux = Node(
        package="twist_mux",
        executable="twist_mux",
        name="twist_mux",
        parameters=[os.path.join(config, "twist_mux.yaml"), {"use_sim_time": use_sim_time}],
        remappings=[("cmd_vel_out", controller_input)],
    )
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("robot", default_value="romi_bot", choices=["romi_bot", "rosmaster_x3_plus"]),
        DeclareLaunchArgument("use_keyboard", default_value="true", choices=["true", "false"],
                              description="Drive with the keyboard: a window, or the terminal running the launch"),
        joy_node,
        keyboard_teleop,
        teleop_twist_joy,
        twist_mux,
    ])
