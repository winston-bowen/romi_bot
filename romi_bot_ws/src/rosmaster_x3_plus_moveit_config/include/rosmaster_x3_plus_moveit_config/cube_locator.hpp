#pragma once

#include "rosmaster_x3_plus_moveit_config/camera_intrinsics.hpp"
#include "rosmaster_x3_plus_moveit_config/i_marker_detector.hpp"

#include <opencv2/core.hpp>

#include <optional>

namespace rosmaster_x3_plus_moveit_config
{

// A cube found in a camera's optical frame: the center of the tag on its top face, and the
// cube's center.
struct CubeCenter
{
  cv::Point3d surface;
  cv::Point3d center;
};

// Estimates the center of a top-tagged cube. No ROS here: the node feeds it.
class CubeLocator
{
public:
  // The tag's ID, the edge of its black square (tag_size) and the cube's height. Throws
  // std::invalid_argument unless 0 < tag_size <= parcel_height: a positive size that fits on
  // the cube.
  CubeLocator(IMarkerDetector & detector, int tag_id, double tag_size, double parcel_height);

  // From a grayscale image and its camera's info. Nothing unless exactly one marker has the
  // tag's ID and the tag's pose fits its corners.
  std::optional<CubeCenter> cube_center(
    const cv::Mat & image, const CameraIntrinsics & info) const;

private:
  IMarkerDetector & detector_;
  int tag_;
  double edge_;
  double height_;
};

}  // namespace rosmaster_x3_plus_moveit_config
