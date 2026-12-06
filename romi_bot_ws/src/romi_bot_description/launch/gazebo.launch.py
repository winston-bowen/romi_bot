import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnShutdown
from launch.conditions import IfCondition, LaunchConfigurationEquals, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue

# Where the robot appears in each world, (x, y, yaw), when the launch does not
# say: a clear patch of floor. Worlds not listed spawn at the origin.
SPAWN_POSES = {}


def stop_gazebo_servers(worlds_dir):
    """An action that stops every Gazebo server running one of our worlds.

    `gz sim` is a wrapper that starts the server as a separate process and
    exits on Ctrl-C without stopping it, so the server lives on as an orphan.
    A later launch would then spawn its robot into that stale world -- the
    controller manager of the new world never starts -- so servers are
    stopped both before this launch starts its own and when it shuts down.
    """
    def stop(_context):
        subprocess.run(["pkill", "-INT", "-f", f"gz sim {worlds_dir}/"],
                       check=False)
        return []
    return OpaqueFunction(function=stop)


def spawn_coordinate(index):
    """The world's spawn coordinate unless the launch overrides it."""
    names = ("spawn_x", "spawn_y", "spawn_yaw")
    return PythonExpression([
        "'", LaunchConfiguration(names[index]), "' or str(",
        repr(SPAWN_POSES), ".get('", LaunchConfiguration("world_name"),
        "', (0.0, 0.0, 0.0))[", str(index), "])",
    ])


def generate_launch_description():
    description_share = get_package_share_directory("romi_bot_description")
    ros_gz_sim_share = get_package_share_directory("ros_gz_sim")

    robot = LaunchConfiguration("robot")
    model = LaunchConfiguration("model")
    world_name = LaunchConfiguration("world_name")
    gui = LaunchConfiguration("gui")
    cameras = LaunchConfiguration("cameras")

    world_path = PathJoinSubstitution(
        [
            description_share,
            "worlds",
            PythonExpression(["'", world_name, "' + '.world'"]),
        ]
    )

    # the world's models, and every package's share folder for the robot's meshes (model://<package>/...)
    resource_paths = [os.path.join(description_share, "models")] + [
        os.path.join(prefix, "share")
        for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep)
        if prefix
    ]
    inherited_resource_path = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    if inherited_resource_path:
        resource_paths.append(inherited_resource_path)
    resource_path = os.pathsep.join(resource_paths)

    robot_description = ParameterValue(
        Command(
            [
                "xacro ",
                model,
                " is_sim:=true",
                " cameras:=",
                cameras,
            ]
        ),
        value_type=str,
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "robot_description": robot_description,
                "use_sim_time": True,
            }
        ],
    )

    gazebo_with_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_args": [world_path, " -r --render-engine ogre2 -v 3"],
            "gz_version": "8",
            "on_exit_shutdown": "true",
        }.items(),
        condition=IfCondition(gui),
    )

    gazebo_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_args": [world_path, " -r -s --render-engine ogre2 -v 3"],
            "gz_version": "8",
            "on_exit_shutdown": "true",
        }.items(),
        condition=UnlessCondition(gui),
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_romi_bot",
        output="screen",
        arguments=[
            "-name",
            robot,
            "-topic",
            "robot_description",
            "-x",
            spawn_coordinate(0),
            "-y",
            spawn_coordinate(1),
            "-Y",
            spawn_coordinate(2),
        ],
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="gazebo_bridge",
        output="screen",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
            # the X3 Plus's lidar, before scan_filter below
            "/scan_unfiltered@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
            "/imu/out@sensor_msgs/msg/Imu[gz.msgs.IMU",
            "/stereo/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
            "/stereo/left/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
            "/stereo/right/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
            "/stereo/left/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            "/stereo/right/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            # the X3 Plus's HP60C depth camera
            "/camera/rgb0/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
            "/camera/rgb0/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            "/camera/depth0/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
            "/camera/depth0/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            "/camera/depth0/image_raw/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked",
            # the X3 Plus holding a parcel (rosmaster_x3_plus_description's sensors.xacro)
            "/gripper/attach@std_msgs/msg/Empty]gz.msgs.Empty",
            "/gripper/detach@std_msgs/msg/Empty]gz.msgs.Empty",
            "/gripper/state@std_msgs/msg/String[gz.msgs.StringMsg",
        ],
        remappings=[
            ("/stereo/left/image_raw", "/camera1/image_raw"),
            ("/stereo/left/camera_info", "/camera1/camera_info"),
            ("/stereo/right/image_raw", "/camera2/image_raw"),
            ("/stereo/right/camera_info", "/camera2/camera_info"),
            ("/camera/depth0/image_raw/points", "/camera/depth0/points"),
        ],
    )

    # the X3 Plus's lidar sees parts of the robot: its scan goes to /scan without them
    scan_filter = Node(
        package="laser_filters",
        executable="scan_to_scan_filter_chain",
        parameters=[
            PathJoinSubstitution([FindPackageShare("rosmaster_x3_plus_description"), "config", "scan_filter.yaml"]),
            {"use_sim_time": True},
        ],
        remappings=[("scan", "scan_unfiltered"), ("scan_filtered", "scan")],
        condition=LaunchConfigurationEquals("robot", "rosmaster_x3_plus"),
    )

    worlds_dir = os.path.join(description_share, "worlds")
    return LaunchDescription(
        [
            stop_gazebo_servers(worlds_dir),
            RegisterEventHandler(
                OnShutdown(on_shutdown=[stop_gazebo_servers(worlds_dir)])
            ),
            DeclareLaunchArgument(
                "robot",
                default_value="romi_bot",
                choices=["romi_bot", "rosmaster_x3_plus"],
                description="Which robot: its model is <robot>_description/urdf/<robot>.urdf.xacro",
            ),
            DeclareLaunchArgument(
                "model",
                default_value=PathJoinSubstitution([
                    FindPackageShare([robot, "_description"]), "urdf", [robot, ".urdf.xacro"],
                ]),
                description="Absolute path to the robot xacro file; overrides robot's",
            ),
            DeclareLaunchArgument(
                "world_name",
                default_value="small_house",
                description="World file name without its .world suffix",
            ),
            DeclareLaunchArgument(
                "spawn_x",
                default_value="",
                description="Spawn x, metres (empty: the world's default)",
            ),
            DeclareLaunchArgument(
                "spawn_y",
                default_value="",
                description="Spawn y, metres (empty: the world's default)",
            ),
            DeclareLaunchArgument(
                "spawn_yaw",
                default_value="",
                description="Spawn heading, radians (empty: the world's default)",
            ),
            DeclareLaunchArgument(
                "gui",
                default_value="true",
                description="Start the Gazebo Sim graphical client",
            ),
            DeclareLaunchArgument(
                "cameras",
                default_value="true",
                choices=["true", "false"],
                description="Render the stereo camera's images; false runs the simulation faster",
            ),
            SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", resource_path),
            SetEnvironmentVariable(
                "GZ_SIM_SERVER_CONFIG_PATH",
                os.path.join(description_share, "config", "gazebo_server.config"),
            ),
            robot_state_publisher,
            gazebo_with_gui,
            gazebo_headless,
            spawn_robot,
            bridge,
            scan_filter,
        ]
    )
