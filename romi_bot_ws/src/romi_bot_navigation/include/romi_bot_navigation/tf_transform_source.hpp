#pragma once

#include "romi_bot_navigation/i_transform_source.hpp"

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include <cstdint>
#include <optional>
#include <string>

namespace romi_bot_navigation
{

// The TF of the node's ROS graph. A lookup waits up to 0.1 s for a transform,
// and when there is none warns, at most every 5 s.
class TfTransformSource final : public ITransformSource
{
public:
  explicit TfTransformSource(rclcpp::Node & node);

  std::optional<Transform> lookup(
    const std::string & target_frame, const std::string & source_frame,
    std::int64_t stamp_ns) override;

private:
  rclcpp::Node & node_;
  tf2_ros::Buffer buffer_;
  // with a thread of its own: a frame can arrive before the transforms of its
  // stamp, which then are waited for
  tf2_ros::TransformListener listener_;
};

}  // namespace romi_bot_navigation
