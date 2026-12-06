from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
import os


def generate_launch_description():

    share = get_package_share_directory("romi_bot_supervision")

    map_name_arg = DeclareLaunchArgument(
        "map_name",
        default_value="small_house",
        description="Map whose named places (config/places_<map_name>.yaml) the app can deliver to",
    )
    places_file_arg = DeclareLaunchArgument(
        "places_file",
        default_value=PathJoinSubstitution([share, "config", PythonExpression(["'places_' + '", LaunchConfiguration("map_name"), "' + '.yaml'"])]),
        description="Named places file; overrides map_name",
    )
    use_sim_time_arg = DeclareLaunchArgument("use_sim_time", default_value="true")
    port_arg = DeclareLaunchArgument("port", default_value="8765", description="Port for the app's page and WebSocket")
    token_arg = DeclareLaunchArgument(
        "token",
        default_value=os.environ.get("SUPERVISION_TOKEN", ""),
        description="Access token the app must send (?token=...); empty allows anyone on the network",
    )
    mock_arg = DeclareLaunchArgument("mock", default_value="false", description="Enable the UI's mock failure buttons")
    robot_arg = DeclareLaunchArgument("robot", default_value="romi_bot", choices=["romi_bot", "rosmaster_x3_plus"],
                                      description="Which robot: the camera its alerts show")
    # the camera whose photo goes with an alert: the Romi's stereo camera's left eye, the X3 Plus's HP60C's colour
    camera_topic = PythonExpression([
        "{'romi_bot': '/camera1/image_raw', 'rosmaster_x3_plus': '/camera/color/image_raw'}['",
        LaunchConfiguration("robot"), "']"])

    supervisor = Node(
        package="romi_bot_supervision",
        executable="supervisor.py",
        name="delivery_supervisor",
        output="screen",
        parameters=[
            {"places_file": LaunchConfiguration("places_file"),
             "use_sim_time": LaunchConfiguration("use_sim_time"),
             "camera_topic": camera_topic}
            ],
    )

    bridge = Node(
        package="romi_bot_supervision",
        executable="bridge.py",
        name="supervision_web_bridge",
        output="screen",
        arguments=[
            "--port", LaunchConfiguration("port"),
            "--token", LaunchConfiguration("token"),
            "--web-root", os.path.join(share, "web"),
            "--mock", LaunchConfiguration("mock"),
            ],
    )

    return LaunchDescription([
        map_name_arg,
        places_file_arg,
        use_sim_time_arg,
        port_arg,
        token_arg,
        mock_arg,
        robot_arg,
        supervisor,
        bridge,
    ])
