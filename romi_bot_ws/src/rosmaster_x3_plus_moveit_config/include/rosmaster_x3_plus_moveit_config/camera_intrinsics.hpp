#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace rosmaster_x3_plus_moveit_config
{

// A camera's sensor_msgs/CameraInfo: the image's size, the distortion model with its
// coefficients D, and the intrinsic matrix K, row by row.
struct CameraIntrinsics
{
  std::uint32_t height;
  std::uint32_t width;
  std::string distortion_model;
  std::array<double, 9> k;
  std::vector<double> d;
};

}  // namespace rosmaster_x3_plus_moveit_config
