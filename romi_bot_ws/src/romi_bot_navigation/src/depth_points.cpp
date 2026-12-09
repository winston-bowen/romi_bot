#include "romi_bot_navigation/depth_points.hpp"

#include <cmath>
#include <cstring>

namespace romi_bot_navigation
{

namespace
{
// pixels between the points kept of the depth image: the costmap's voxels are far coarser, and
// the few points that remain get through to nav2 as one small message
constexpr std::uint32_t stride = 8;

template<typename Sample>
Sample sample_at(const std::vector<std::uint8_t> & data, std::size_t offset)
{
  Sample sample;
  std::memcpy(&sample, data.data() + offset, sizeof(Sample));
  return sample;
}
}  // namespace

std::optional<std::vector<Point>> depth_points(
  const DepthImage & image, const CameraIntrinsics & info)
{
  const bool millimetres = image.encoding == "16UC1";
  if (!millimetres && image.encoding != "32FC1") {
    return std::nullopt;
  }
  const std::size_t sample_bytes = millimetres ? sizeof(std::uint16_t) : sizeof(float);
  if (image.step < image.width * sample_bytes ||
    image.data.size() < static_cast<std::size_t>(image.step) * image.height)
  {
    return std::nullopt;
  }
  std::vector<Point> points;
  for (std::uint32_t v = stride / 2; v < image.height; v += stride) {
    for (std::uint32_t u = stride / 2; u < image.width; u += stride) {
      const std::size_t offset = static_cast<std::size_t>(v) * image.step + u * sample_bytes;
      const double z = millimetres ?
        sample_at<std::uint16_t>(image.data, offset) * .001 :
        static_cast<double>(sample_at<float>(image.data, offset));
      if (std::isfinite(z) && z > 0) {
        points.push_back({(u - info.k[2]) * z / info.k[0], (v - info.k[5]) * z / info.k[4], z});
      }
    }
  }
  return points;
}

}  // namespace romi_bot_navigation
