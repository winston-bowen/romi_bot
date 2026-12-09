#include "rosmaster_x3_plus_moveit_config/depth_check.hpp"

#include <opencv2/calib3d.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace rosmaster_x3_plus_moveit_config
{

bool depth_confirms(
  const cv::Mat & depth, const CameraIntrinsics & info, const cv::Point3d & point)
{
  const bool millimetres = depth.type() == CV_16UC1;
  if (point.z <= 0 || (!millimetres && depth.type() != CV_32FC1)) {
    return false;
  }
  std::vector<cv::Point2d> projected;
  cv::projectPoints(
    std::vector<cv::Point3d>{point}, cv::Vec3d{}, cv::Vec3d{}, cv::Matx33d(info.k.data()),
    cv::Mat(info.d), projected);
  const double u = std::rint(projected[0].x);
  const double v = std::rint(projected[0].y);
  if (!(1 <= u && u < depth.cols - 1 && 1 <= v && v < depth.rows - 1)) {
    return false;
  }
  std::vector<double> samples;
  const int x = static_cast<int>(u);
  const int y = static_cast<int>(v);
  for (int row = y - 1; row <= y + 1; ++row) {
    for (int column = x - 1; column <= x + 1; ++column) {
      const double sample =
        millimetres ? depth.at<std::uint16_t>(row, column) : depth.at<float>(row, column);
      if (std::isfinite(sample) && sample > 0) {
        samples.push_back(sample);
      }
    }
  }
  if (samples.size() < 5) {
    return false;
  }
  std::sort(samples.begin(), samples.end());
  const std::size_t middle = samples.size() / 2;
  const double median =
    samples.size() % 2 ? samples[middle] : (samples[middle - 1] + samples[middle]) / 2;
  const double measured = median * (millimetres ? .001 : 1.);
  return std::abs(measured - point.z) <= .015;
}

}  // namespace rosmaster_x3_plus_moveit_config
