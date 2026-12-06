"""Optional Romi stereo odometry and RTAB-Map stereo/RGB-D + scan mapping."""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def vision(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    romi = value("robot") == "romi_bot"
    odometry = value("stereo_odometry") != "off"
    mapping = value("visual_slam") == "true"
    if not (mapping or odometry):
        return []
    if odometry and not romi:
        raise ValueError("stereo_odometry requires the Romi stereo camera")
    clock = {"use_sim_time": value("use_sim_time").lower() == "true"}
    # reliable (1): a frame is nearly a megabyte, and best effort (2) drops all of it for one lost fragment: rtabmap got
    # no synchronized data from the images this way
    sync = {**clock, "frame_id": "base_footprint", "approx_sync": True,
            "approx_sync_max_interval": 0.03, "qos_image": 1, "qos_camera_info": 1}
    nodes = []
    if romi:
        for eye in ("camera1", "camera2"):
            nodes.append(Node(package="image_proc", executable="rectify_node", namespace=eye,
                              parameters=[clock], remappings=[("image", "image_raw")]))
        images = [("left/image_rect", "/camera1/image_rect"), ("right/image_rect", "/camera2/image_rect"),
                  ("left/camera_info", "/camera1/camera_info"), ("right/camera_info", "/camera2/camera_info")]
    else:
        for stream in ("color", "depth"):
            nodes.append(Node(package="image_proc", executable="rectify_node", namespace="camera/" + stream,
                              parameters=[clock], remappings=[("image", "image_raw")]))
        # the depth camera's pixels are fewer per degree than the color camera's: filled, registering them leaves no
        # holes between them for the cloud to lose
        nodes.append(Node(package="depth_image_proc", executable="register_node",
                          parameters=[clock, {"fill_upsampling_holes": True}],
                          remappings=[("depth/image_rect", "/camera/depth0/image_rect"),
                                      ("depth/camera_info", "/camera/depth0/camera_info"),
                                      ("rgb/camera_info", "/camera/rgb0/camera_info"),
                                      ("depth_registered/image_rect", "/camera/registered_depth")]))
        images = [("rgb/image", "/camera/rgb0/image_rect"), ("rgb/camera_info", "/camera/rgb0/camera_info"),
                  ("depth/image", "/camera/registered_depth")]
    if odometry:
        # its status line for every frame is too much for a launch's terminal; the warnings stay
        nodes.append(Node(package="rtabmap_odom", executable="stereo_odometry", output="screen",
                          ros_arguments=["--log-level", "warn"],
                          parameters=[sync, {"publish_tf": False, "odom_frame_id": "visual_odom"}],
                          remappings=images + [("odom", "/visual_odometry")]))
    if mapping:
        # RTAB-Map's direct stereo callback does not synchronize LaserScan.
        # Pack the pair first so its RGBDImage + scan callback receives both.
        nodes.append(Node(package="rtabmap_sync", executable="stereo_sync" if romi else "rgbd_sync",
                          parameters=[sync], remappings=images + [("rgbd_image", "/vision/rgbd_image")]))
        nodes.append(Node(package="rtabmap_slam", executable="rtabmap", output="screen",
                          parameters=[sync, {"subscribe_rgbd": True, "subscribe_rgb": False, "subscribe_depth": False,
                                             "subscribe_scan": True, "qos_scan": 2, "Grid/Sensor": "2",
                                             # free space along the lidar's rays: without it only cells under the
                                             # floor the cameras see are free, and an RGB-D camera looking ahead sees none
                                             "Grid/RayTracing": "true",
                                             # the 3D map: cloud_map (cloud_obstacles and cloud_ground) and an OctoMap
                                             # (octomap_full, octomap_occupied_space, ...) come from the same local
                                             # grids as /map, and are made only while something subscribes to them
                                             "Grid/3D": "true",
                                             "database_path": os.path.expanduser(value("visual_database")),
                                             "Reg/Force3DoF": "true", "publish_tf": True}],
                          remappings=[("rgbd_image", "/vision/rgbd_image"), ("odom", "/odometry/filtered"), ("scan", "/scan"), ("map", "/map")]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="romi_bot", choices=["romi_bot", "rosmaster_x3_plus"]),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("stereo_odometry", default_value="off", choices=["off", "observe", "fuse"]),
        DeclareLaunchArgument("visual_slam", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("visual_database", default_value=["~/.ros/", LaunchConfiguration("robot"), "_visual.db"]),
        OpaqueFunction(function=vision),
    ])
