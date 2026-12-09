#pragma once

#include <opencv2/core.hpp>

#include <array>
#include <vector>

namespace rosmaster_x3_plus_moveit_config
{

// A marker found in an image: its ID and its corners in the image, clockwise from the
// marker's top left.
struct Marker
{
  int id;
  std::array<cv::Point2f, 4> corners;
};

// Something that finds the markers (AprilTags) in an image.
class IMarkerDetector
{
public:
  virtual ~IMarkerDetector() = default;
  // Every marker found in a grayscale image.
  virtual std::vector<Marker> detect(const cv::Mat & image) = 0;
};

}  // namespace rosmaster_x3_plus_moveit_config
