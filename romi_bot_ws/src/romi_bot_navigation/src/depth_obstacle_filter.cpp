#include "romi_bot_navigation/depth_obstacle_filter.hpp"

#include "romi_bot_navigation/geometry.hpp"
#include "romi_bot_navigation/outside_robot.hpp"

#include <utility>

namespace romi_bot_navigation
{

namespace
{
// the arm's links in order, ending with its gripper
const char * const arm_links[] = {
  "arm_link1", "arm_link2", "arm_link3", "arm_link4", "arm_link5", "grasp_link"};
}  // namespace

DepthObstacleFilter::DepthObstacleFilter(ITransformSource & transforms)
: transforms_{transforms},
  info_{}
{
}

void DepthObstacleFilter::set_info(const CameraIntrinsics & info)
{
  info_ = info;
}

Filtered DepthObstacleFilter::filter(const DepthImage & image)
{
  if (!info_ || info_->frame_id != image.frame_id || info_->k[0] <= 0 || info_->k[4] <= 0) {
    return {FilterOutcome::Dropped, {}};
  }
  const auto transform = [&](const std::string & frame) {
      return transforms_.lookup("base_footprint", frame, image.stamp_ns);
    };
  const std::optional<Transform> sensor = transform(image.frame_id);
  if (!sensor) {
    return {FilterOutcome::Dropped, {}};
  }
  std::vector<Point> joints;
  for (const char * link : arm_links) {
    const std::optional<Transform> joint = transform(link);
    if (!joint) {
      return {FilterOutcome::Dropped, {}};
    }
    joints.push_back(joint->translation);
  }
  std::optional<std::vector<Point>> xyz = depth_points(image, *info_);
  if (!xyz) {
    return {FilterOutcome::UnexpectedEncoding, {}};
  }
  if (!xyz->empty()) {
    const std::vector<bool> keep = outside_robot(transform_points(*xyz, *sensor), joints);
    std::size_t kept = 0;
    for (std::size_t i = 0; i < xyz->size(); ++i) {
      if (keep[i]) {
        (*xyz)[kept++] = (*xyz)[i];
      }
    }
    xyz->resize(kept);
  }
  return {FilterOutcome::Points, std::move(*xyz)};
}

}  // namespace romi_bot_navigation
