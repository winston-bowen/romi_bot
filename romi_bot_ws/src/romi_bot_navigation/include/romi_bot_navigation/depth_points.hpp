#pragma once

#include "romi_bot_navigation/geometry.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace romi_bot_navigation
{

// What the points need of a sensor_msgs/Image of depth: its bytes, row after
// row, `step` bytes apart.
struct DepthImage
{
  std::string frame_id;
  std::int64_t stamp_ns;
  std::string encoding;
  std::uint32_t height;
  std::uint32_t width;
  std::uint32_t step;
  const std::vector<std::uint8_t> & data;
};

// What they need of its sensor_msgs/CameraInfo: the optical frame and the
// intrinsic matrix K, row by row.
struct CameraIntrinsics
{
  std::string frame_id;
  std::array<double, 9> k;
};

// The points, in the image's optical frame, of every 8th pixel in both
// directions that has a depth: the image's 16-bit millimetres or float metres.
// Nothing for any other encoding, or when the bytes are fewer than the image.
std::optional<std::vector<Point>> depth_points(
  const DepthImage & image, const CameraIntrinsics & info);

}  // namespace romi_bot_navigation
