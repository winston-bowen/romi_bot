#pragma once

#include "rosmaster_x3_plus_moveit_config/aruco_marker_detector.hpp"
#include "rosmaster_x3_plus_moveit_config/cube_locator.hpp"

#include <geometry_msgs/msg/point_stamped.hpp>
#include <message_filters/subscriber.hpp>
#include <message_filters/sync_policies/approximate_time.hpp>
#include <message_filters/synchronizer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace rosmaster_x3_plus_moveit_config
{

// Estimates the center of a top-tagged cube in the robot base at exposure time, from the
// wrist camera's colour and depth images with their infos (/camera/rgb0, /camera/depth0, the
// four taken within 30 ms of each other): the AprilTag on the cube's top face gives its pose,
// and the depth image confirms that surface. Publishes the center on parcel/center
// (geometry_msgs/PointStamped, in base_footprint, with the image's stamp).
// Parameters: tag_id (0), tag_size (0.022: the black square's edge, in metres) and
// parcel_height (0.030).
class ParcelDetector final : public rclcpp::Node
{
public:
  ParcelDetector();

private:
  using Image = sensor_msgs::msg::Image;
  using CameraInfo = sensor_msgs::msg::CameraInfo;
  using SyncPolicy =
    message_filters::sync_policies::ApproximateTime<Image, CameraInfo, Image, CameraInfo>;

  void detect(
    const Image::ConstSharedPtr & image, const CameraInfo::ConstSharedPtr & info,
    const Image::ConstSharedPtr & depth, const CameraInfo::ConstSharedPtr & depth_info);

  ArucoMarkerDetector markers_;
  CubeLocator locator_;
  tf2_ros::Buffer tf_buffer_;
  // with a thread of its own: a frame can arrive before the transforms of its stamp, which
  // then are waited for
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr publisher_;
  message_filters::Subscriber<Image> image_subscriber_;
  message_filters::Subscriber<CameraInfo> info_subscriber_;
  message_filters::Subscriber<Image> depth_subscriber_;
  message_filters::Subscriber<CameraInfo> depth_info_subscriber_;
  message_filters::Synchronizer<SyncPolicy> synchronizer_;
};

}  // namespace rosmaster_x3_plus_moveit_config
