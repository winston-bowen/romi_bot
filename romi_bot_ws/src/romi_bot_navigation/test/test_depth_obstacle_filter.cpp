#include "romi_bot_navigation/depth_obstacle_filter.hpp"

#include <gtest/gtest.h>

#include <cstring>
#include <map>
#include <string>
#include <vector>

namespace
{

using romi_bot_navigation::CameraIntrinsics;
using romi_bot_navigation::DepthImage;
using romi_bot_navigation::DepthObstacleFilter;
using romi_bot_navigation::FilterOutcome;
using romi_bot_navigation::Point;
using romi_bot_navigation::Transform;

class Transforms final : public romi_bot_navigation::ITransformSource
{
public:
  Transforms()
  : poses{}, requests{}, stamps{}
  {
    // the optical frame 0.5 m behind the base's origin, looking ahead (z forward, x right, y down)
    poses["optical"] = {{-.5, 0., .2}, {-.5, .5, -.5, .5}};
    for (const char * link :
      {"arm_link1", "arm_link2", "arm_link3", "arm_link4", "arm_link5", "grasp_link"})
    {
      poses[link] = {{5., 5., 5.}, {0., 0., 0., 1.}};
    }
  }

  std::optional<Transform> lookup(
    const std::string & target_frame, const std::string & source_frame,
    std::int64_t stamp_ns) override
  {
    requests.push_back(target_frame + " <- " + source_frame);
    stamps.push_back(stamp_ns);
    const auto pose = poses.find(source_frame);
    if (target_frame != "base_footprint" || pose == poses.end()) {
      return std::nullopt;
    }
    return pose->second;
  }

  std::map<std::string, Transform> poses;
  std::vector<std::string> requests;
  std::vector<std::int64_t> stamps;
};

const CameraIntrinsics camera{"optical", {8., 0., 4., 0., 8., 4., 0., 0., 1.}};

// 24 x 8 pixels, 32FC1: the pixels sampled are (4, 4), (12, 4) and (20, 4)
std::vector<std::uint8_t> depths(float first, float second, float third)
{
  std::vector<float> samples(24 * 8, 9.f);
  samples[4 * 24 + 4] = first;
  samples[4 * 24 + 12] = second;
  samples[4 * 24 + 20] = third;
  std::vector<std::uint8_t> data(samples.size() * sizeof(float));
  std::memcpy(data.data(), samples.data(), data.size());
  return data;
}

DepthImage image(const std::vector<std::uint8_t> & data, const std::string & encoding = "32FC1")
{
  return {"optical", 123456789, encoding, 8, 24, 24 * 4, data};
}

TEST(DepthObstacleFilter, PublishesThePointsOutsideTheRobotInTheOpticalFrame)
{
  Transforms transforms;
  DepthObstacleFilter filter{transforms};
  filter.set_info(camera);
  // In base_footprint: (.1, 0, .2) is in the chassis box; (.5, -1, .2) and (1.5, -4, .2) are not
  const auto data = depths(.6f, 1.f, 2.f);
  const auto filtered = filter.filter(image(data));
  ASSERT_EQ(filtered.outcome, FilterOutcome::Points);
  ASSERT_EQ(filtered.points.size(), 2u);
  EXPECT_NEAR(filtered.points[0].x, 1., 1e-12);
  EXPECT_NEAR(filtered.points[0].y, 0., 1e-12);
  EXPECT_NEAR(filtered.points[0].z, 1., 1e-12);
  EXPECT_NEAR(filtered.points[1].x, 4., 1e-12);
  EXPECT_NEAR(filtered.points[1].z, 2., 1e-12);
}

TEST(DepthObstacleFilter, ExcludesWhatIsNearTheArmWhereItWasWhenTheImageWasTaken)
{
  Transforms transforms;
  transforms.poses["arm_link2"] = {{.5, -1., 0.}, {0., 0., 0., 1.}};
  transforms.poses["arm_link3"] = {{.5, -1., .5}, {0., 0., 0., 1.}};
  DepthObstacleFilter filter{transforms};
  filter.set_info(camera);
  const auto data = depths(0.f, 1.f, 2.f);
  const auto filtered = filter.filter(image(data));
  ASSERT_EQ(filtered.outcome, FilterOutcome::Points);
  ASSERT_EQ(filtered.points.size(), 1u);  // (.5, -1, .2) is on the arm, (1.5, -4, .2) is not
  EXPECT_NEAR(filtered.points[0].z, 2., 1e-12);
  for (const std::int64_t stamp : transforms.stamps) {
    EXPECT_EQ(stamp, 123456789);
  }
}

TEST(DepthObstacleFilter, PublishesNoPointsWhenThereAreNone)
{
  Transforms transforms;
  DepthObstacleFilter filter{transforms};
  filter.set_info(camera);
  const auto data = depths(0.f, 0.f, 0.f);
  EXPECT_EQ(filter.filter(image(data)).outcome, FilterOutcome::Points);
}

TEST(DepthObstacleFilter, DropsFramesWithoutCameraInfoOfTheirOwnFrame)
{
  Transforms transforms;
  DepthObstacleFilter filter{transforms};
  const auto data = depths(1.f, 2.f, 3.f);
  EXPECT_EQ(filter.filter(image(data)).outcome, FilterOutcome::Dropped);
  filter.set_info({"another", camera.k});
  EXPECT_EQ(filter.filter(image(data)).outcome, FilterOutcome::Dropped);
  filter.set_info({"optical", {0., 0., 4., 0., 8., 4., 0., 0., 1.}});
  EXPECT_EQ(filter.filter(image(data)).outcome, FilterOutcome::Dropped);
  filter.set_info({"optical", {8., 0., 4., 0., -8., 4., 0., 0., 1.}});
  EXPECT_EQ(filter.filter(image(data)).outcome, FilterOutcome::Dropped);
  EXPECT_TRUE(transforms.requests.empty());
  filter.set_info(camera);
  EXPECT_EQ(filter.filter(image(data)).outcome, FilterOutcome::Points);
}

TEST(DepthObstacleFilter, DropsAFrameWhenATransformIsMissing)
{
  Transforms transforms;
  DepthObstacleFilter filter{transforms};
  filter.set_info(camera);
  const auto data = depths(1.f, 2.f, 3.f);
  transforms.poses.erase("grasp_link");
  EXPECT_EQ(filter.filter(image(data)).outcome, FilterOutcome::Dropped);
  transforms.poses.erase("optical");
  EXPECT_EQ(filter.filter(image(data)).outcome, FilterOutcome::Dropped);
}

TEST(DepthObstacleFilter, ReportsAnUnexpectedEncodingOnceTheTransformsAreThere)
{
  Transforms transforms;
  DepthObstacleFilter filter{transforms};
  filter.set_info(camera);
  const auto data = depths(1.f, 2.f, 3.f);
  EXPECT_EQ(filter.filter(image(data, "8UC1")).outcome, FilterOutcome::UnexpectedEncoding);
  transforms.poses.erase("arm_link5");
  EXPECT_EQ(filter.filter(image(data, "8UC1")).outcome, FilterOutcome::Dropped);
}

}  // namespace
