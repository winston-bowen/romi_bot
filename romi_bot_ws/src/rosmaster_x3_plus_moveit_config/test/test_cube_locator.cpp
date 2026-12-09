#include "rosmaster_x3_plus_moveit_config/cube_locator.hpp"

#include <gtest/gtest.h>

#include <opencv2/calib3d.hpp>

#include <stdexcept>
#include <vector>

namespace
{

using rosmaster_x3_plus_moveit_config::CameraIntrinsics;
using rosmaster_x3_plus_moveit_config::CubeLocator;
using rosmaster_x3_plus_moveit_config::IMarkerDetector;
using rosmaster_x3_plus_moveit_config::Marker;

class Markers final : public IMarkerDetector
{
public:
  Markers()
  : markers{}, detections{0}
  {
  }

  std::vector<Marker> detect(const cv::Mat &) override
  {
    ++detections;
    return markers;
  }

  std::vector<Marker> markers;
  int detections;
};

const CameraIntrinsics camera{
  480, 640, "plumb_bob", {500., 0., 320., 0., 500., 240., 0., 0., 1.}, {.1, -.05, 0., 0., 0.}};

// The 22 mm tag of a 30 mm cube, 20 cm from the camera and slanted to it
const cv::Vec3d rotation{2.8, .15, .1};
const cv::Vec3d translation{.01, -.02, .2};

// The tag's corners in the image the camera takes of it
Marker marker(int id)
{
  const double h = .011;
  const std::vector<cv::Point3d> square{{-h, h, 0}, {h, h, 0}, {h, -h, 0}, {-h, -h, 0}};
  std::vector<cv::Point2d> pixels;
  cv::projectPoints(
    square, rotation, translation, cv::Matx33d(camera.k.data()), cv::Mat(camera.d), pixels);
  return {id, {cv::Point2f(pixels[0]), cv::Point2f(pixels[1]), cv::Point2f(pixels[2]),
      cv::Point2f(pixels[3])}};
}

const cv::Mat image(480, 640, CV_8UC1, cv::Scalar(255));

TEST(CubeLocator, FindsTheCubeCenterHalfAHeightBelowTheTagAlongItsNormal)
{
  Markers markers;
  markers.markers = {marker(0)};
  const CubeLocator locator{markers, 0, .022, .030};
  const auto cube = locator.cube_center(image, camera);
  ASSERT_TRUE(cube);
  cv::Matx33d matrix;
  cv::Rodrigues(rotation, matrix);
  for (int i = 0; i < 3; ++i) {
    const double surface[] = {cube->surface.x, cube->surface.y, cube->surface.z};
    const double center[] = {cube->center.x, cube->center.y, cube->center.z};
    EXPECT_NEAR(surface[i], translation[i], 1e-4) << i;
    EXPECT_NEAR(center[i], translation[i] - .015 * matrix(i, 2), 1e-4) << i;
  }
}

TEST(CubeLocator, NeedsExactlyOneMarkerWithTheTagID)
{
  Markers markers;
  const CubeLocator locator{markers, 0, .022, .030};
  EXPECT_FALSE(locator.cube_center(image, camera));  // none
  markers.markers = {marker(7)};
  EXPECT_FALSE(locator.cube_center(image, camera));  // another tag
  markers.markers = {marker(0), marker(0)};
  EXPECT_FALSE(locator.cube_center(image, camera));  // two
  markers.markers = {marker(7), marker(0)};
  EXPECT_TRUE(locator.cube_center(image, camera));  // one of its own, and another tag
}

TEST(CubeLocator, RejectsCornersThatAreOffTheSquareTagByMoreThan2Pixels)
{
  Markers markers;
  markers.markers = {marker(0)};
  const CubeLocator locator{markers, 0, .022, .030};
  markers.markers[0].corners[2].x += .5f;
  EXPECT_TRUE(locator.cube_center(image, camera));
  markers.markers[0].corners[2].x += 10.f;
  EXPECT_FALSE(locator.cube_center(image, camera));
}

TEST(CubeLocator, LooksForNothingInAnImageOrCameraItCannotUse)
{
  Markers markers;
  markers.markers = {marker(0)};
  const CubeLocator locator{markers, 0, .022, .030};
  CameraIntrinsics other = camera;
  other.distortion_model = "equidistant";
  EXPECT_FALSE(locator.cube_center(image, other));
  other = camera;
  other.k[0] = 0.;
  EXPECT_FALSE(locator.cube_center(image, other));
  other = camera;
  other.k[4] = -500.;
  EXPECT_FALSE(locator.cube_center(image, other));
  other = camera;
  other.width = 320;
  EXPECT_FALSE(locator.cube_center(image, other));
  EXPECT_FALSE(locator.cube_center(cv::Mat(480, 320, CV_8UC1, cv::Scalar(255)), camera));
  EXPECT_EQ(markers.detections, 0);
  other = camera;
  other.distortion_model = "rational_polynomial";
  other.d = {.1, -.05, 0., 0., 0., 0., 0., 0.};
  EXPECT_TRUE(locator.cube_center(image, other));
}

TEST(CubeLocator, NeedsAPositiveTagSizeThatFitsOnTheCube)
{
  Markers markers;
  EXPECT_THROW((CubeLocator{markers, 0, 0., .030}), std::invalid_argument);
  EXPECT_THROW((CubeLocator{markers, 0, -.022, .030}), std::invalid_argument);
  EXPECT_THROW((CubeLocator{markers, 0, .031, .030}), std::invalid_argument);
  EXPECT_NO_THROW((CubeLocator{markers, 0, .030, .030}));
}

}  // namespace
