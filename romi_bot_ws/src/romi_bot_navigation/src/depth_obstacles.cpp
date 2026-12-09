#include "romi_bot_navigation/depth_obstacles.hpp"

#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace romi_bot_navigation
{

namespace
{
// reliable from a reliable camera: a frame is about a megabyte, and best effort drops all of it
// for one lost fragment
rclcpp::QoS reliable_if_available()
{
  return rclcpp::QoS{1}.reliability_best_available();
}

sensor_msgs::msg::PointCloud2 xyz_cloud(
  const std_msgs::msg::Header & header, const std::vector<Point> & points)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header = header;
  cloud.height = 1;
  sensor_msgs::PointCloud2Modifier modifier{cloud};
  modifier.setPointCloud2Fields(
    3, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1, sensor_msgs::msg::PointField::FLOAT32,
    "z", 1, sensor_msgs::msg::PointField::FLOAT32);
  modifier.resize(points.size());
  sensor_msgs::PointCloud2Iterator<float> x{cloud, "x"};
  sensor_msgs::PointCloud2Iterator<float> y{cloud, "y"};
  sensor_msgs::PointCloud2Iterator<float> z{cloud, "z"};
  for (const Point & point : points) {
    *x = static_cast<float>(point.x);
    *y = static_cast<float>(point.y);
    *z = static_cast<float>(point.z);
    ++x;
    ++y;
    ++z;
  }
  return cloud;
}
}  // namespace

DepthObstacles::DepthObstacles()
: rclcpp::Node{"depth_obstacles"},
  transforms_{*this},
  filter_{transforms_},
  publisher_{create_publisher<sensor_msgs::msg::PointCloud2>(
      "navigation/depth_points", rclcpp::SensorDataQoS{})},
  // The image rather than the camera's own cloud: Gazebo's has its points in the camera's
  // x-forward frame under its optical frame's name
  info_subscription_{create_subscription<sensor_msgs::msg::CameraInfo>(
      "/camera/depth0/camera_info", reliable_if_available(),
      [this](const sensor_msgs::msg::CameraInfo & info) {
        filter_.set_info({info.header.frame_id, info.k});
      })},
  image_subscription_{create_subscription<sensor_msgs::msg::Image>(
      "/camera/depth0/image_raw", reliable_if_available(),
      [this](const sensor_msgs::msg::Image & image) {filter(image);})}
{
}

void DepthObstacles::filter(const sensor_msgs::msg::Image & image)
{
  const Filtered filtered = filter_.filter(
    {image.header.frame_id, rclcpp::Time{image.header.stamp}.nanoseconds(), image.encoding,
      image.height, image.width, image.step, image.data});
  if (filtered.outcome == FilterOutcome::UnexpectedEncoding) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "Unexpected depth encoding %s", image.encoding.c_str());
  } else if (filtered.outcome == FilterOutcome::Points) {
    publisher_->publish(xyz_cloud(image.header, filtered.points));
  }
}

}  // namespace romi_bot_navigation
