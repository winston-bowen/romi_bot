#include "rosmaster_x3_plus_moveit_config/depth_check.hpp"

#include <gtest/gtest.h>

#include <limits>

namespace
{

using rosmaster_x3_plus_moveit_config::CameraIntrinsics;
using rosmaster_x3_plus_moveit_config::depth_confirms;

// 32 x 24 pixels, fx = fy = 20, principal point (16, 12), no distortion
const CameraIntrinsics camera{24, 32, "plumb_bob", {20., 0., 16., 0., 20., 12., 0., 0., 1.}, {}};

// A point 2 m ahead, .2 m right and .1 m up of the optical axis: pixel (18, 11)
const cv::Point3d point{.2, -.1, 2.};

// A depth image of far away walls, but for the 3 x 3 pixels around (x, y)
cv::Mat depth_around(int type, double wall, int x, int y, double value)
{
  cv::Mat depth(24, 32, type, cv::Scalar(wall));
  depth(cv::Rect(x - 1, y - 1, 3, 3)) = cv::Scalar(value);
  return depth;
}

TEST(DepthCheck, ConfirmsAPointWhereTheDepthImageMeasuresItsRangeWithin15Millimetres)
{
  EXPECT_TRUE(depth_confirms(depth_around(CV_32FC1, 9., 18, 11, 2.), camera, point));
  EXPECT_TRUE(depth_confirms(depth_around(CV_32FC1, 9., 18, 11, 2.014), camera, point));
  EXPECT_TRUE(depth_confirms(depth_around(CV_32FC1, 9., 18, 11, 1.986), camera, point));
  EXPECT_FALSE(depth_confirms(depth_around(CV_32FC1, 9., 18, 11, 2.016), camera, point));
  EXPECT_FALSE(depth_confirms(depth_around(CV_32FC1, 9., 18, 11, 1.984), camera, point));
  EXPECT_FALSE(depth_confirms(depth_around(CV_32FC1, 9., 14, 11, 2.), camera, point));
}

TEST(DepthCheck, ReadsMillimetresOfA16BitDepthImage)
{
  EXPECT_TRUE(depth_confirms(depth_around(CV_16UC1, 9000., 18, 11, 2000.), camera, point));
  EXPECT_FALSE(depth_confirms(depth_around(CV_16UC1, 9000., 18, 11, 2020.), camera, point));
}

TEST(DepthCheck, NeedsAtLeastFiveOfTheNinePixelsToHaveADepth)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  cv::Mat depth = depth_around(CV_32FC1, 9., 18, 11, 2.);
  depth.at<float>(10, 17) = 0.f;
  depth.at<float>(10, 18) = nan;
  depth.at<float>(10, 19) = -1.f;
  depth.at<float>(11, 17) = std::numeric_limits<float>::infinity();
  EXPECT_TRUE(depth_confirms(depth, camera, point));  // five are left
  depth.at<float>(11, 19) = 0.f;
  EXPECT_FALSE(depth_confirms(depth, camera, point));
}

TEST(DepthCheck, TakesTheMedianOfTheDepths)
{
  cv::Mat depth = depth_around(CV_32FC1, 9., 18, 11, 2.);
  // outliers are in a minority
  depth.at<float>(10, 17) = 9.f;
  depth.at<float>(10, 18) = 9.f;
  depth.at<float>(10, 19) = 9.f;
  depth.at<float>(11, 17) = 0.2f;
  EXPECT_TRUE(depth_confirms(depth, camera, point));
  // six depths, the middle two 2.0 and 2.02
  cv::Mat even = depth_around(CV_32FC1, 9., 18, 11, 2.);
  even.at<float>(10, 17) = 0.f;
  even.at<float>(10, 18) = 0.f;
  even.at<float>(10, 19) = 0.f;
  even.at<float>(11, 17) = 2.02f;
  even.at<float>(11, 18) = 2.02f;
  even.at<float>(11, 19) = 2.02f;
  EXPECT_TRUE(depth_confirms(even, camera, {.2, -.1, 2.0}));
  EXPECT_TRUE(depth_confirms(even, camera, {.2, -.1, 2.02}));
  EXPECT_FALSE(depth_confirms(even, camera, {.2, -.1, 2.03}));
}

TEST(DepthCheck, RejectsAPointBehindTheCameraOrWhoseWindowIsNotInTheImage)
{
  const cv::Mat depth(24, 32, CV_32FC1, cv::Scalar(1.));
  EXPECT_TRUE(depth_confirms(depth, camera, {.7, 0., 1.}));    // pixel (30, 12)
  EXPECT_FALSE(depth_confirms(depth, camera, {.75, 0., 1.}));  // pixel (31, 12)
  EXPECT_TRUE(depth_confirms(depth, camera, {-.75, 0., 1.}));  // pixel (1, 12)
  EXPECT_FALSE(depth_confirms(depth, camera, {-.8, 0., 1.}));  // pixel (0, 12)
  EXPECT_FALSE(depth_confirms(depth, camera, {0., .55, 1.}));  // pixel (16, 23)
  EXPECT_FALSE(depth_confirms(depth, camera, {0., 0., 0.}));
  EXPECT_FALSE(depth_confirms(depth, camera, {0., 0., -1.}));
}

TEST(DepthCheck, ProjectsThePointThroughTheLensDistortion)
{
  // the point is at pixel (26, 12) without distortion, at (25, 12) with it; the depth image
  // is a ramp that is 1 m at column 25 and .1 m farther with each column
  cv::Mat ramp(24, 32, CV_32FC1);
  for (int column = 0; column < ramp.cols; ++column) {
    ramp.col(column) = cv::Scalar(1. + .1 * (column - 25));
  }
  const CameraIntrinsics barrel{
    24, 32, "plumb_bob", {20., 0., 16., 0., 20., 12., 0., 0., 1.}, {-.5, 0., 0., 0., 0.}};
  const cv::Point3d edge{.5, 0., 1.};
  EXPECT_TRUE(depth_confirms(ramp, barrel, edge));
  EXPECT_FALSE(depth_confirms(ramp, camera, edge));
}

}  // namespace
