#!/usr/bin/env python3
"""A few points of the X3 Plus's depth image for nav2's costmap, without the robot and its payload."""
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener, TransformException
from tf2_sensor_msgs.tf2_sensor_msgs import transform_points

# pixels between the points kept of the depth image: the costmap's voxels are far coarser, and the few points that
# remain get through to nav2 as one small message
STRIDE = 8


def depth_points(image, info):
    """The points, in the image's optical frame, of every STRIDE'th pixel in both directions that has a depth: the
    image's 16-bit millimetres or float metres."""
    encoding = {'16UC1': (np.uint16, .001), '32FC1': (np.float32, 1.)}.get(image.encoding)
    if encoding is None:
        return None
    rows = np.arange(STRIDE // 2, image.height, STRIDE)
    columns = np.arange(STRIDE // 2, image.width, STRIDE)
    depth = np.frombuffer(image.data, encoding[0]).reshape(image.height, -1)[np.ix_(rows, columns)] * encoding[1]
    v, u = np.meshgrid(rows, columns, indexing='ij')
    valid = np.isfinite(depth) & (depth > 0)
    z = depth[valid]
    return np.stack(((u[valid] - info.k[2]) * z / info.k[0], (v[valid] - info.k[5]) * z / info.k[4], z), axis=1)


def outside_robot(points, joints):
    # Fixed decks and electronics, then capsules along the measured arm pose.
    keep = ~((np.abs(points[:, 0]) < .18) & (np.abs(points[:, 1]) < .15) & (points[:, 2] < .28))
    for a, b, radius in zip(joints, joints[1:], (.045, .045, .05, .055, .07)):
        axis = b - a
        u = np.clip(np.sum((points - a) * axis, axis=1) / max(axis @ axis, 1e-9), 0., 1.)
        delta = points - (a + u[:, None] * axis)
        keep &= np.sum(delta * delta, axis=1) > radius**2
    return keep


class DepthObstacles(Node):
    def __init__(self):
        super().__init__('depth_obstacles')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.info = None
        self.pub = self.create_publisher(PointCloud2, 'navigation/depth_points', qos_profile_sensor_data)
        # reliable from a reliable camera: a frame is about a megabyte, and best effort drops all of it for one lost
        # fragment. The image rather than the camera's own cloud: Gazebo's has its points in the camera's x-forward
        # frame under its optical frame's name
        reliable_if_available = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_AVAILABLE)
        self.create_subscription(CameraInfo, '/camera/depth0/camera_info', self.set_info, reliable_if_available)
        self.create_subscription(Image, '/camera/depth0/image_raw', self.filter, reliable_if_available)

    def set_info(self, info):
        self.info = info

    def filter(self, image):
        info = self.info
        if info is None or info.header.frame_id != image.header.frame_id or info.k[0] <= 0 or info.k[4] <= 0:
            return
        stamp = Time.from_msg(image.header.stamp)
        try:
            def transform(frame):
                return self.tf.lookup_transform('base_footprint', frame, stamp, timeout=Duration(seconds=.1)).transform
            sensor = transform(image.header.frame_id)
            joints = []
            for link in ('arm_link1', 'arm_link2', 'arm_link3', 'arm_link4', 'arm_link5', 'grasp_link'):
                t = transform(link).translation
                joints.append(np.array([t.x, t.y, t.z]))
        except TransformException as exc:
            self.get_logger().warn(str(exc), throttle_duration_sec=5.)
            return
        xyz = depth_points(image, info)
        if xyz is None:
            self.get_logger().warn(f'Unexpected depth encoding {image.encoding}', throttle_duration_sec=5.)
            return
        if len(xyz):
            base = transform_points(xyz, sensor)
            xyz = xyz[outside_robot(base, joints)]
        self.pub.publish(point_cloud2.create_cloud_xyz32(image.header, xyz))


if __name__ == '__main__':
    rclpy.init()
    node = DepthObstacles()
    try:
        # several threads: a frame can arrive before the transforms of its stamp, which then are waited for
        rclpy.spin(node, executor=MultiThreadedExecutor(num_threads=2))
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
