#pragma once

#include "romi_bot_navigation/depth_obstacle_filter.hpp"
#include "romi_bot_navigation/tf_transform_source.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace romi_bot_navigation
{

// A few points of the X3 Plus's depth image for nav2's costmap, without the
// robot and its payload: /camera/depth0/image_raw (16-bit millimetres or float
// metres) and /camera/depth0/camera_info in, navigation/depth_points (the
// points that are not the robot, in the image's optical frame) out.
class DepthObstacles final : public rclcpp::Node
{
public:
  DepthObstacles();

private:
  void filter(const sensor_msgs::msg::Image & image);

  TfTransformSource transforms_;
  DepthObstacleFilter filter_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_subscription_;
};

}  // namespace romi_bot_navigation
