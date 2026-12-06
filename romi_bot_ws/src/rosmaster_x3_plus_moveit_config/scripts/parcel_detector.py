#!/usr/bin/env python3
"""Estimate the center of a top-tagged cube in the robot base at exposure time."""
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from message_filters import Subscriber, ApproximateTimeSynchronizer
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformListener, TransformException
from rclpy.time import Time

DICTIONARY = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
PARAMETERS = cv2.aruco.DetectorParameters_create()
# the tag is about 6 pixels a cell at the viewing distance: the corners of its contour are too coarse to decode it
PARAMETERS.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
# reliable from a reliable camera: a frame is about a megabyte, and best effort drops all of it for one lost fragment
RELIABLE_IF_AVAILABLE = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_AVAILABLE)


def cube_center(image, info, tag_id, edge, height):
    if info.k[0] <= 0 or info.k[4] <= 0 or image.shape != (info.height, info.width):
        return None
    if info.distortion_model not in ('plumb_bob', 'rational_polynomial'):
        return None
    corners, ids, _ = cv2.aruco.detectMarkers(image, DICTIONARY, parameters=PARAMETERS)
    matches = [] if ids is None else np.flatnonzero(ids.ravel() == tag_id)
    if len(matches) != 1:
        return None
    pixels = corners[matches[0]].reshape(4, 2)
    h = edge / 2
    square = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]])
    k, d = np.reshape(info.k, (3, 3)), np.array(info.d)
    ok, rotation, translation = cv2.solvePnP(square, pixels, k, d, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok or not np.isfinite(translation).all() or translation[2, 0] <= 0:
        return None
    projected, _ = cv2.projectPoints(square, rotation, translation, k, d)
    if np.max(np.linalg.norm(projected.reshape(4, 2) - pixels, axis=1)) > 2:
        return None
    normal = cv2.Rodrigues(rotation)[0][:, 2]
    return translation.ravel(), translation.ravel() - normal * height / 2


class ParcelDetector(Node):
    def __init__(self):
        super().__init__('parcel_detector')
        self.tag = self.declare_parameter('tag_id', 0).value
        self.edge = self.declare_parameter('tag_size', 0.022).value
        self.height = self.declare_parameter('parcel_height', 0.030).value
        if not 0 < self.edge <= self.height:
            raise ValueError('Expected a positive tag size fitting on the cube')
        self.bridge = CvBridge()
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.pub = self.create_publisher(PointStamped, 'parcel/center', 5)
        image = Subscriber(self, Image, '/camera/rgb0/image_raw', qos_profile=RELIABLE_IF_AVAILABLE)
        info = Subscriber(self, CameraInfo, '/camera/rgb0/camera_info', qos_profile=RELIABLE_IF_AVAILABLE)
        depth = Subscriber(self, Image, '/camera/depth0/image_raw', qos_profile=RELIABLE_IF_AVAILABLE)
        depth_info = Subscriber(self, CameraInfo, '/camera/depth0/camera_info', qos_profile=RELIABLE_IF_AVAILABLE)
        self.sync = ApproximateTimeSynchronizer([image, info, depth, depth_info], 8, 0.030)
        self.sync.registerCallback(self.detect)

    def detect(self, image, info, depth, depth_info):
        if (not image.header.frame_id or image.header.frame_id != info.header.frame_id
                or not depth.header.frame_id or depth.header.frame_id != depth_info.header.frame_id
                or depth.encoding not in ('16UC1', '32FC1') or depth_info.k[0] <= 0
                or depth_info.distortion_model not in ('plumb_bob', 'rational_polynomial')
                or (depth.height, depth.width) != (depth_info.height, depth_info.width)):
            return
        estimate = cube_center(self.bridge.imgmsg_to_cv2(image, 'mono8'), info,
                               self.tag, self.edge, self.height)
        if estimate is None:
            return
        surface, center = estimate
        p = PointStamped(header=image.header)
        p.point.x, p.point.y, p.point.z = map(float, surface)
        stamp = Time.from_msg(image.header.stamp)
        try:
            optical = self.tf.lookup_transform(depth.header.frame_id, image.header.frame_id, stamp,
                                               timeout=Duration(seconds=.1))
            t = do_transform_point(p, optical).point
            if t.z <= 0:
                return
            uv, _ = cv2.projectPoints(np.array([[t.x, t.y, t.z]]), np.zeros(3), np.zeros(3),
                                      np.reshape(depth_info.k, (3, 3)), np.array(depth_info.d))
            u, v = np.rint(uv.ravel()).astype(int)
            if not (1 <= u < depth.width-1 and 1 <= v < depth.height-1):
                return
            samples = self.bridge.imgmsg_to_cv2(depth)[v-1:v+2, u-1:u+2]
            samples = samples[np.isfinite(samples) & (samples > 0)]
            if len(samples) < 5:
                return
            measured = np.median(samples) * (.001 if depth.encoding == '16UC1' else 1.)
            if abs(measured - t.z) > .015:
                return
            tf = self.tf.lookup_transform('base_footprint', image.header.frame_id, stamp,
                                          timeout=Duration(seconds=.1))
        except TransformException as exc:
            self.get_logger().warn(str(exc), throttle_duration_sec=5.)
            return
        p.point.x, p.point.y, p.point.z = map(float, center)
        out = do_transform_point(p, tf)
        out.header.stamp = image.header.stamp
        self.pub.publish(out)


if __name__ == '__main__':
    rclpy.init()
    node = ParcelDetector()
    try:
        rclpy.spin(node, executor=MultiThreadedExecutor(num_threads=2))
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
