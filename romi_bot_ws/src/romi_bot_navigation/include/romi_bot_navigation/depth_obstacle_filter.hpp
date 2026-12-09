#pragma once

#include "romi_bot_navigation/depth_points.hpp"
#include "romi_bot_navigation/i_transform_source.hpp"

#include <optional>
#include <vector>

namespace romi_bot_navigation
{

enum class FilterOutcome
{
  Dropped,             // nothing to publish
  UnexpectedEncoding,  // nothing to publish: the image is neither 16UC1 nor 32FC1
  Points,              // publish the points
};

struct Filtered
{
  FilterOutcome outcome;
  std::vector<Point> points;
};

// A few points of the X3 Plus's depth image for nav2's costmap, without the
// robot and its payload. No ROS here: the node feeds it.
class DepthObstacleFilter
{
public:
  explicit DepthObstacleFilter(ITransformSource & transforms);

  // From the depth camera's info.
  void set_info(const CameraIntrinsics & info);
  // The image's points outside the robot, in its optical frame, tested where
  // the robot and the arm were when the image was taken. Dropped until the
  // camera's info has come for the image's frame, and when a transform is
  // missing.
  Filtered filter(const DepthImage & image);

private:
  ITransformSource & transforms_;
  std::optional<CameraIntrinsics> info_;
};

}  // namespace romi_bot_navigation
