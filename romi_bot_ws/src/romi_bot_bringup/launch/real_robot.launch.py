import glob
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import AndSubstitution, LaunchConfiguration, NotSubstitution
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def package_launch(package, launch_file, arguments=None, condition=None):
    return IncludeLaunchDescription(
        os.path.join(get_package_share_directory(package), "launch", launch_file),
        launch_arguments=(arguments or {}).items(),
        condition=condition,
    )


def lidar(context):
    """rplidar_ros on /dev/rplidar, where this computer has one (the robot's own); started again if it stops."""
    if not os.path.exists("/dev/rplidar"):
        return [LogInfo(msg="No /dev/rplidar here: running without the lidar")]
    return [Node(
        package="rplidar_ros",
        executable="rplidar_composition",
        name="rplidar_node",
        parameters=[os.path.join(get_package_share_directory("romi_bot_bringup"), "config", "rplidar_a1.yaml")],
        output="screen",
        respawn=True,
        respawn_delay=2.0,
    )]


def cameras(context):
    """camera_ros for the stereo camera's two IMX219s, where this computer has them (the robot's own): camera1 is the
    left eye, libcamera's camera 1, and camera2 the right, camera 0. Both in one process: a camera_ros process that
    starts resets the other camera's image flips."""
    if len(glob.glob("/sys/bus/i2c/drivers/imx219/*-0010")) < 2:
        return [LogInfo(msg="No stereo camera here: running without the cameras")]

    def eye(name, camera):
        return ComposableNode(
            package="camera_ros",
            plugin="camera::CameraNode",
            name=name,
            parameters=[{
                "camera": camera,
                **({"camera_info_url": LaunchConfiguration(name + "_calibration").perform(context)}
                   if LaunchConfiguration(name + "_calibration").perform(context) else {}),
                # the whole sensor, binned, scaled to 640x480 at 15 frames per second
                "sensor_mode": "1640:1232",
                "width": 640,
                "height": 480,
                "FrameDurationLimits": [66667, 66667],
                "frame_id": f"{name}_optical_frame",
            }],
        )
    return [ComposableNodeContainer(
        name="stereo_camera_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container",
        composable_node_descriptions=[eye("camera1", 1), eye("camera2", 0)],
        output="screen",
    )]


def network_interface(context):
    """Cyclone DDS on network_interface, where this computer has it (the robot's own); left to choose, Cyclone takes
    one interface, and on the robot's Raspberry Pi that can be the board's USB network, which other computers don't reach."""
    interface = LaunchConfiguration("network_interface").perform(context)
    if not os.path.exists(os.path.join("/sys/class/net", interface)):
        return [LogInfo(msg=f"No {interface} here: Cyclone DDS picks the network interface")]
    return [SetEnvironmentVariable(
        "CYCLONEDDS_URI",
        f'<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="{interface}"/>'
        "</Interfaces></General></Domain></CycloneDDS>",
    )]


def generate_launch_description():
    """The real robot: the wheels and IMU through the BeagleBone Blue, the lidar, the EKF, and AMCL in a map or slam_toolbox making one."""
    visual_slam, use_slam = LaunchConfiguration("visual_slam"), LaunchConfiguration("use_slam")
    # visual_slam's RTAB-Map takes the place of both AMCL and slam_toolbox
    lidar_mapping = IfCondition(AndSubstitution(NotSubstitution(visual_slam), use_slam))
    amcl = IfCondition(AndSubstitution(NotSubstitution(visual_slam), NotSubstitution(use_slam)))
    wall_time = {"use_sim_time": "false"}

    hardware = package_launch(
        "romi_bot_firmware", "hardware_interface.launch.py", {"board_address": LaunchConfiguration("board_address")}
    )

    def rviz(config, condition):
        return Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", os.path.join(get_package_share_directory("romi_bot_description"), "rviz", config)],
            output="screen",
            condition=condition,
        )

    want_rviz = LaunchConfiguration("rviz")
    return LaunchDescription([
        DeclareLaunchArgument("visual_slam", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("stereo_odometry", default_value="off", choices=["off", "observe", "fuse"]),
        DeclareLaunchArgument("use_slam", default_value="false",
                              description="true: make a map with slam_toolbox; false: AMCL in map_name's map"),
        DeclareLaunchArgument("board_address", default_value="192.168.6.2",
                              description="IPv4 address of the BeagleBone Blue as this computer reaches it; "
                                          "the default is the robot's USB network, from its Raspberry Pi"),
        DeclareLaunchArgument("rviz", default_value="false",
                              description="Start RViz too (on a computer with a display)"),
        DeclareLaunchArgument("camera1_calibration", default_value=""),
        DeclareLaunchArgument("camera2_calibration", default_value=""),
        DeclareLaunchArgument("network_interface", default_value="wlan0",
                              description="Network interface ROS talks on, where this computer has it; "
                                          "the default is the robot's Wi-Fi, on its Raspberry Pi"),
        OpaqueFunction(function=network_interface),
        hardware,
        # the controllers once the controller manager is up, then the rest
        TimerAction(period=4.0, actions=[package_launch("romi_bot_controller", "controller.launch.py")]),
        TimerAction(period=10.0, actions=[
            package_launch("romi_bot_controller", "teleop.launch.py", wall_time),
            package_launch("romi_bot_localization", "local_localization.launch.py", wall_time),
            OpaqueFunction(function=lidar),
            OpaqueFunction(function=cameras),
        ]),
        TimerAction(period=20.0, actions=[
            package_launch("romi_bot_localization", "global_localization.launch.py", wall_time, amcl),
            package_launch("romi_bot_mapping", "slam.launch.py", wall_time, lidar_mapping),
            rviz("mapping.rviz", IfCondition(AndSubstitution(want_rviz, NotSubstitution(visual_slam)))),
            rviz("visual_slam.rviz", IfCondition(AndSubstitution(want_rviz, visual_slam))),
        ]),
    ])
