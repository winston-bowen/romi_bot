#include "rosmaster_x3_plus_moveit_config/cube_locator.hpp"

#include <opencv2/calib3d.hpp>

#include <cmath>
#include <stdexcept>
#include <vector>

namespace rosmaster_x3_plus_moveit_config
{

CubeLocator::CubeLocator(
  IMarkerDetector & detector, int tag_id, double tag_size, double parcel_height)
: detector_{detector},
  tag_{tag_id},
  edge_{tag_size},
  height_{parcel_height}
{
  if (!(0 < edge_ && edge_ <= height_)) {
    throw std::invalid_argument("Expected a positive tag size fitting on the cube");
  }
}

std::optional<CubeCenter> CubeLocator::cube_center(
  const cv::Mat & image, const CameraIntrinsics & info) const
{
  if (info.k[0] <= 0 || info.k[4] <= 0 || static_cast<std::uint32_t>(image.rows) != info.height ||
    static_cast<std::uint32_t>(image.cols) != info.width)
  {
    return std::nullopt;
  }
  if (info.distortion_model != "plumb_bob" && info.distortion_model != "rational_polynomial") {
    return std::nullopt;
  }
  const std::vector<Marker> markers = detector_.detect(image);
  const Marker * match = nullptr;
  int matches = 0;
  for (const Marker & marker : markers) {
    if (marker.id == tag_) {
      match = &marker;
      ++matches;
    }
  }
  if (matches != 1) {
    return std::nullopt;
  }
  const std::vector<cv::Point2f> pixels(match->corners.begin(), match->corners.end());
  const double h = edge_ / 2;
  const std::vector<cv::Point3d> square{{-h, h, 0}, {h, h, 0}, {h, -h, 0}, {-h, -h, 0}};
  const cv::Matx33d k(info.k.data());
  const cv::Mat d(info.d);
  cv::Vec3d rotation;
  cv::Vec3d translation;
  const bool ok =
    cv::solvePnP(square, pixels, k, d, rotation, translation, false, cv::SOLVEPNP_ITERATIVE);
  if (!ok || !std::isfinite(translation[0]) || !std::isfinite(translation[1]) ||
    !std::isfinite(translation[2]) || translation[2] <= 0)
  {
    return std::nullopt;
  }
  std::vector<cv::Point2d> projected;
  cv::projectPoints(square, rotation, translation, k, d, projected);
  for (std::size_t i = 0; i < pixels.size(); ++i) {
    const double dx = projected[i].x - pixels[i].x;
    const double dy = projected[i].y - pixels[i].y;
    if (std::sqrt(dx * dx + dy * dy) > 2) {
      return std::nullopt;
    }
  }
  cv::Matx33d matrix;
  cv::Rodrigues(rotation, matrix);
  const cv::Vec3d normal(matrix(0, 2), matrix(1, 2), matrix(2, 2));
  return CubeCenter{
    {translation[0], translation[1], translation[2]},
    {translation[0] - normal[0] * height_ / 2, translation[1] - normal[1] * height_ / 2,
      translation[2] - normal[2] * height_ / 2}};
}

}  // namespace rosmaster_x3_plus_moveit_config
