import os

from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from launch import LaunchDescription
from launch.actions import LogInfo, OpaqueFunction
from launch_ros.actions import Node


def camera(context):
    """The HP60C depth camera through Angstrong's ascamera driver, on the simulation's topics: /camera/rgb0/...,
    /camera/depth0/image_raw (millimetres, 16UC1, registered to the colour image) and /camera/depth0/points. The
    driver picks what to stream from its topics' names, which must keep rgb0, depth0 and points in them.

    The driver is not in this repository (Angstrong's SDK libraries come without a licence to redistribute): it is
    Yahboom's ascam_ros2_ws ascamera package, built in its own workspace (README). Where it isn't built, this does
    nothing."""
    try:
        prefix = get_package_prefix("ascamera")
    except PackageNotFoundError:
        return [LogInfo(msg="No ascamera package here: running without the HP60C")]
    # The driver installs only its node: its configuration files and SDK libraries stay in its source folder.
    source = os.path.normpath(os.path.join(prefix, "..", "..", "src", "ascamera"))
    libraries = os.path.join(source, "libs", "lib", "aarch64-linux-gnu")
    return [
        Node(
            package="ascamera",
            executable="ascamera_node",
            namespace="camera",
            # The SDK opens the camera's USB device directly, which only root may write on the robot's computer:
            # the node runs as root in the container (sudo -E keeps ROS_DOMAIN_ID and the rest). Its messages go by
            # UDP, not Fast DDS's shared memory, whose root-owned segments other users' nodes cannot open.
            prefix=(f"sudo -E env LD_LIBRARY_PATH={libraries}:{os.environ.get('LD_LIBRARY_PATH', '')} "
                    "FASTDDS_BUILTIN_TRANSPORTS=UDPv4"),
            parameters=[{
                "confiPath": os.path.join(source, "configurationfiles"),
                # the robot's model places the camera; with this off every message is in camera_ascamera_0
                "pub_tfTree": False,
            }],
            remappings=[
                ("~/rgb0/image", "/camera/rgb0/image_raw"),
                ("~/rgb0/camera_info", "/camera/rgb0/camera_info"),
                ("~/depth0/image_raw", "/camera/depth0/image_raw"),
                ("~/depth0/camera_info", "/camera/depth0/camera_info"),
                ("~/depth0/points", "/camera/depth0/points"),
            ],
            respawn=True,
            respawn_delay=3.0,
            output="screen",
        ),
        # The driver's frame is the colour camera's optical frame, which the model calls camera_color_optical_frame.
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            arguments=["--frame-id", "camera_color_optical_frame", "--child-frame-id", "camera_ascamera_0"],
        ),
    ]


def generate_launch_description():
    """The real X3 Plus's HP60C depth camera, where its driver is built."""
    return LaunchDescription([OpaqueFunction(function=camera)])
