#include "romi_bot_navigation/depth_points.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

namespace
{

using romi_bot_navigation::CameraIntrinsics;
using romi_bot_navigation::DepthImage;
using romi_bot_navigation::depth_points;

// fx 100, fy 200, principal point (12, 8)
const CameraIntrinsics camera{"optical", {100., 0., 12., 0., 200., 8., 0., 0., 1.}};

template<typename Sample>
std::vector<std::uint8_t> bytes(const std::vector<Sample> & samples)
{
  std::vector<std::uint8_t> data(samples.size() * sizeof(Sample));
  std::memcpy(data.data(), samples.data(), data.size());
  return data;
}

TEST(DepthPoints, TakesEvery8thPixelFromThe4thAndUnprojectsItAtItsDepth)
{
  const auto data = bytes(std::vector<float>(24 * 16, 2.f));
  const auto points = depth_points({"optical", 0, "32FC1", 16, 24, 24 * 4, data}, camera);
  ASSERT_TRUE(points);
  // columns 4, 12 and 20 of rows 4 and 12
  ASSERT_EQ(points->size(), 6u);
  const double columns[] = {(4 - 12) * 2. / 100, 0., (20 - 12) * 2. / 100};
  const double rows[] = {(4 - 8) * 2. / 200, (12 - 8) * 2. / 200};
  for (std::size_t i = 0; i < points->size(); ++i) {
    EXPECT_NEAR((*points)[i].x, columns[i % 3], 1e-12) << i;
    EXPECT_NEAR((*points)[i].y, rows[i / 3], 1e-12) << i;
    EXPECT_EQ((*points)[i].z, 2.);
  }
}

TEST(DepthPoints, ReadsMillimetresFromRowsAStepApart)
{
  // 16 x 8 pixels, 8 bytes of padding after each row; only (4, 4) and (12, 4) are sampled
  const std::size_t step = 16 * 2 + 8;
  std::vector<std::uint16_t> samples(8 * step / 2, 7000);
  samples[4 * step / 2 + 4] = 1500;
  samples[4 * step / 2 + 12] = 0;
  const auto data = bytes(samples);
  const auto points = depth_points({"optical", 0, "16UC1", 8, 16, step, data}, camera);
  ASSERT_TRUE(points);
  ASSERT_EQ(points->size(), 1u);
  EXPECT_NEAR((*points)[0].z, 1.5, 1e-12);
  EXPECT_NEAR((*points)[0].x, (4 - 12) * 1.5 / 100, 1e-12);
  EXPECT_NEAR((*points)[0].y, (4 - 8) * 1.5 / 200, 1e-12);
}

TEST(DepthPoints, SkipsPixelsWithoutADepth)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  // 40 x 8 pixels: columns 4, 12, 20, 28 and 36 of row 4 are sampled
  std::vector<float> samples(40 * 8, 3.f);
  const float row[] = {0.f, nan, inf, -1.f, 0.5f};
  for (int i = 0; i < 5; ++i) {
    samples[4 * 40 + 4 + 8 * i] = row[i];
  }
  const auto data = bytes(samples);
  const auto points = depth_points({"optical", 0, "32FC1", 8, 40, 40 * 4, data}, camera);
  ASSERT_TRUE(points);
  ASSERT_EQ(points->size(), 1u);
  EXPECT_EQ((*points)[0].z, 0.5);
  EXPECT_NEAR((*points)[0].x, (36 - 12) * 0.5 / 100, 1e-12);
}

TEST(DepthPoints, HasNothingForOtherEncodingsOrFewerBytesThanTheImage)
{
  const auto data = bytes(std::vector<float>(24 * 16, 2.f));
  EXPECT_FALSE(depth_points({"optical", 0, "8UC1", 16, 24, 24 * 4, data}, camera));
  EXPECT_FALSE(depth_points({"optical", 0, "rgb8", 16, 24, 24 * 4, data}, camera));
  EXPECT_FALSE(depth_points({"optical", 0, "32FC1", 17, 24, 24 * 4, data}, camera));
  EXPECT_FALSE(depth_points({"optical", 0, "32FC1", 16, 24, 24 * 3, data}, camera));
}

}  // namespace
