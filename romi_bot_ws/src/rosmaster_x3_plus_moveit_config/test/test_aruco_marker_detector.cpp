#include "rosmaster_x3_plus_moveit_config/aruco_marker_detector.hpp"

#include "rosmaster_x3_plus_moveit_config/cube_locator.hpp"

#include <gtest/gtest.h>

#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <vector>

namespace
{

using rosmaster_x3_plus_moveit_config::ArucoMarkerDetector;
using rosmaster_x3_plus_moveit_config::CameraIntrinsics;
using rosmaster_x3_plus_moveit_config::CubeLocator;

const CameraIntrinsics camera{
  480, 640, "plumb_bob", {500., 0., 320., 0., 500., 240., 0., 0., 1.}, {}};

// The tag's black square is 22 mm across
constexpr double edge = .022;

struct Tag
{
  int id;
  cv::Vec3d rotation;
  cv::Vec3d translation;
};

// 20 and 25 cm from the camera, slanted to it
const Tag tag0{0, {2.8, .15, .1}, {.01, -.02, .2}};
const Tag tag7{7, {3.0, -.1, .2}, {-.04, .03, .25}};

// The corners of the tag's black square in the image the camera takes of it
std::vector<cv::Point2f> corners(const Tag & tag)
{
  const double h = edge / 2;
  const std::vector<cv::Point3d> square{{-h, h, 0}, {h, h, 0}, {h, -h, 0}, {-h, -h, 0}};
  std::vector<cv::Point2d> pixels;
  cv::projectPoints(
    square, tag.rotation, tag.translation, cv::Matx33d(camera.k.data()), cv::noArray(), pixels);
  return std::vector<cv::Point2f>(pixels.begin(), pixels.end());
}

// A white image with the tags, each drawn 12 pixels a cell and warped to where the camera sees it
cv::Mat render(const std::vector<Tag> & tags)
{
  const int side = 8 * 12;  // its 6 x 6 cells and the black border around them
  const float last = side - .5f;
  const std::vector<cv::Point2f> drawn_corners{
    {-.5f, -.5f}, {last, -.5f}, {last, last}, {-.5f, last}};
  cv::Mat image(480, 640, CV_8UC1, cv::Scalar(255));
  for (const Tag & tag : tags) {
    cv::Mat drawn;
    cv::aruco::drawMarker(
      cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11), tag.id, side, drawn, 1);
    cv::Mat warped;
    cv::warpPerspective(
      drawn, warped, cv::getPerspectiveTransform(drawn_corners, corners(tag)), image.size(),
      cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(255));
    cv::min(image, warped, image);
  }
  return image;
}

TEST(ArucoMarkerDetector, FindsATagWithItsCornersClockwiseFromItsTopLeft)
{
  ArucoMarkerDetector detector;
  const auto markers = detector.detect(render({tag0}));
  ASSERT_EQ(markers.size(), 1u);
  EXPECT_EQ(markers[0].id, 0);
  const auto expected = corners(tag0);
  for (std::size_t i = 0; i < 4; ++i) {
    EXPECT_NEAR(markers[0].corners[i].x, expected[i].x, 1.) << i;
    EXPECT_NEAR(markers[0].corners[i].y, expected[i].y, 1.) << i;
  }
}

TEST(ArucoMarkerDetector, FindsEveryTagOfTheFamilyAndNothingInABlankImage)
{
  ArucoMarkerDetector detector;
  std::vector<int> ids;
  for (const auto & marker : detector.detect(render({tag7, tag0}))) {
    ids.push_back(marker.id);
  }
  std::sort(ids.begin(), ids.end());
  EXPECT_EQ(ids, (std::vector<int>{0, 7}));
  EXPECT_TRUE(detector.detect(render({})).empty());
}

TEST(ArucoMarkerDetector, LetsCubeLocatorFindTheCubeToAFewMillimetres)
{
  ArucoMarkerDetector detector;
  const cv::Mat image = render({tag7, tag0});
  const auto cube = CubeLocator{detector, 0, edge, .030}.cube_center(image, camera);
  ASSERT_TRUE(cube);
  cv::Matx33d matrix;
  cv::Rodrigues(tag0.rotation, matrix);
  const double surface[] = {cube->surface.x, cube->surface.y, cube->surface.z};
  const double center[] = {cube->center.x, cube->center.y, cube->center.z};
  for (int i = 0; i < 3; ++i) {
    EXPECT_NEAR(surface[i], tag0.translation[i], .001) << i;
    EXPECT_NEAR(center[i], tag0.translation[i] - .015 * matrix(i, 2), .001) << i;
  }
  EXPECT_FALSE(CubeLocator(detector, 3, edge, .030).cube_center(image, camera));
}

}  // namespace
