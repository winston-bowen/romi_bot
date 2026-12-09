#pragma once

#include "rosmaster_x3_plus_moveit_config/camera_intrinsics.hpp"

#include <opencv2/core.hpp>

namespace rosmaster_x3_plus_moveit_config
{

// Whether a depth image (16-bit millimetres or float metres) measures a point, given in the
// image's optical frame, where the point projects: the median of the 3 x 3 pixels around that
// place that have a depth, at least 5 of them, within 15 mm of the point's.
bool depth_confirms(
  const cv::Mat & depth, const CameraIntrinsics & info, const cv::Point3d & point);

}  // namespace rosmaster_x3_plus_moveit_config
