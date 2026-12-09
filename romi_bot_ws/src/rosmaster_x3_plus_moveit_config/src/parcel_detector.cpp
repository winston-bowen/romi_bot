#include "rosmaster_x3_plus_moveit_config/parcel_detector.hpp"

#include "rosmaster_x3_plus_moveit_config/depth_check.hpp"

#include <cv_bridge/cv_bridge.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <chrono>
#include <functional>
#include <memory>

namespace rosmaster_x3_plus_moveit_config
{

namespace
{
// reliable from a reliable camera: a frame is about a megabyte, and best effort drops all of it
// for one lost fragment
rmw_qos_profile_t reliable_if_available()
{
  return rclcpp::QoS{5}.reliability_best_available().get_rmw_qos_profile();
}

CameraIntrinsics intrinsics(const sensor_msgs::msg::CameraInfo & info)
{
  return {info.height, info.width, info.distortion_model, info.k, info.d};
}
}  // namespace

ParcelDetector::ParcelDetector()
: rclcpp::Node{"parcel_detector"},
  markers_{},
  locator_{
    markers_, static_cast<int>(declare_parameter<int>("tag_id", 0)),
    declare_parameter<double>("tag_size", 0.022),
    declare_parameter<double>("parcel_height", 0.030)},
  // waits in wall time, whatever /clock does
  tf_buffer_{std::make_shared<rclcpp::Clock>()},
  tf_listener_{tf_buffer_, this},
  publisher_{create_publisher<geometry_msgs::msg::PointStamped>("parcel/center", 5)},
  image_subscriber_{this, "/camera/rgb0/image_raw", reliable_if_available()},
  info_subscriber_{this, "/camera/rgb0/camera_info", reliable_if_available()},
  depth_subscriber_{this, "/camera/depth0/image_raw", reliable_if_available()},
  depth_info_subscriber_{this, "/camera/depth0/camera_info", reliable_if_available()},
  synchronizer_{
    SyncPolicy{8}, image_subscriber_, info_subscriber_, depth_subscriber_, depth_info_subscriber_}
{
  synchronizer_.setMaxIntervalDuration(rclcpp::Duration::from_seconds(0.030));
  synchronizer_.registerCallback(
    std::bind(
      &ParcelDetector::detect, this, std::placeholders::_1, std::placeholders::_2,
      std::placeholders::_3, std::placeholders::_4));
}

void ParcelDetector::detect(
  const Image::ConstSharedPtr & image, const CameraInfo::ConstSharedPtr & info,
  const Image::ConstSharedPtr & depth, const CameraInfo::ConstSharedPtr & depth_info)
{
  if (image->header.frame_id.empty() || image->header.frame_id != info->header.frame_id ||
    depth->header.frame_id.empty() || depth->header.frame_id != depth_info->header.frame_id ||
    (depth->encoding != "16UC1" && depth->encoding != "32FC1") || depth_info->k[0] <= 0 ||
    (depth_info->distortion_model != "plumb_bob" &&
    depth_info->distortion_model != "rational_polynomial") ||
    depth->height != depth_info->height || depth->width != depth_info->width)
  {
    return;
  }
  const std::optional<CubeCenter> estimate =
    locator_.cube_center(cv_bridge::toCvShare(image, "mono8")->image, intrinsics(*info));
  if (!estimate) {
    return;
  }
  geometry_msgs::msg::PointStamped p;
  p.header = image->header;
  p.point.x = estimate->surface.x;
  p.point.y = estimate->surface.y;
  p.point.z = estimate->surface.z;
  const tf2::TimePoint stamp = tf2_ros::fromMsg(image->header.stamp);
  const std::chrono::milliseconds timeout{100};
  geometry_msgs::msg::TransformStamped base;
  try {
    const geometry_msgs::msg::TransformStamped optical = tf_buffer_.lookupTransform(
      depth->header.frame_id, image->header.frame_id, stamp, timeout);
    geometry_msgs::msg::PointStamped t;
    tf2::doTransform(p, t, optical);
    if (!depth_confirms(
        cv_bridge::toCvShare(depth)->image, intrinsics(*depth_info),
        {t.point.x, t.point.y, t.point.z}))
    {
      return;
    }
    base = tf_buffer_.lookupTransform("base_footprint", image->header.frame_id, stamp, timeout);
  } catch (const tf2::TransformException & exception) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", exception.what());
    return;
  }
  p.point.x = estimate->center.x;
  p.point.y = estimate->center.y;
  p.point.z = estimate->center.z;
  geometry_msgs::msg::PointStamped out;
  tf2::doTransform(p, out, base);
  out.header.stamp = image->header.stamp;
  publisher_->publish(out);
}

}  // namespace rosmaster_x3_plus_moveit_config
