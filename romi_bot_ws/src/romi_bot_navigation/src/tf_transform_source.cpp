#include "romi_bot_navigation/tf_transform_source.hpp"

#include <chrono>
#include <memory>

namespace romi_bot_navigation
{

TfTransformSource::TfTransformSource(rclcpp::Node & node)
: node_{node},
  // waits in wall time, whatever /clock does
  buffer_{std::make_shared<rclcpp::Clock>()},
  listener_{buffer_, &node}
{
}

std::optional<Transform> TfTransformSource::lookup(
  const std::string & target_frame, const std::string & source_frame, std::int64_t stamp_ns)
{
  try {
    const auto transform = buffer_.lookupTransform(
      target_frame, source_frame, tf2::TimePoint{std::chrono::nanoseconds{stamp_ns}},
      std::chrono::milliseconds{100}).transform;
    return Transform{
      {transform.translation.x, transform.translation.y, transform.translation.z},
      {transform.rotation.x, transform.rotation.y, transform.rotation.z, transform.rotation.w}};
  } catch (const tf2::TransformException & exception) {
    RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000, "%s", exception.what());
    return std::nullopt;
  }
}

}  // namespace romi_bot_navigation
