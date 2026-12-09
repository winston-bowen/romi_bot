#include "romi_bot_navigation/outside_robot.hpp"

#include <gtest/gtest.h>

#include <vector>

namespace
{

using romi_bot_navigation::Point;
using romi_bot_navigation::outside_robot;

// an arm far from where the points are
const std::vector<Point> far_arm{{5., 5., 5.}, {5., 5., 5.1}};

TEST(OutsideRobot, ExcludesTheChassisBoxFromTheFloorUp)
{
  const std::vector<Point> points{
    {0., 0., .1},     // inside
    {.17, .14, .27},  // inside, near a corner
    {0., 0., -.5},    // below the floor is inside: the box has no bottom
    {.19, 0., .1},    // ahead of the box
    {0., .16, .1},    // beside it
    {-.19, 0., .1},   // behind it
    {0., 0., .29},    // above it
  };
  EXPECT_EQ(
    outside_robot(points, far_arm),
    (std::vector<bool>{false, false, false, true, true, true, true}));
}

TEST(OutsideRobot, ExcludesWhatIsWithinACapsuleRadiusOfAJointSegment)
{
  const std::vector<Point> joints{{.3, .3, .5}, {.3, .3, .8}};  // radius .045
  const std::vector<Point> points{
    {.34, .3, .65},   // beside the middle, within the radius
    {.35, .3, .65},   // beside the middle, outside it
    {.3, .3, .84},    // beyond the end, within the radius of its point
    {.3, .3, .85},    // beyond the end, outside it: not the infinite cylinder
    {.3, .3, .46},    // before the start, within the radius of its point
    {.3, .3, .45},    // before the start, outside it
  };
  EXPECT_EQ(
    outside_robot(points, joints), (std::vector<bool>{false, true, false, true, false, true}));
}

TEST(OutsideRobot, TakesAJointSegmentOfNoLengthAsItsPoint)
{
  const std::vector<Point> joints{{.3, .3, .5}, {.3, .3, .5}};
  const std::vector<Point> points{{.3, .3, .54}, {.3, .3, .46}, {.3, .35, .5}, {.3, .3, .6}};
  EXPECT_EQ(outside_robot(points, joints), (std::vector<bool>{false, false, true, true}));
}

TEST(OutsideRobot, GivesEachCapsuleItsOwnRadius)
{
  // a vertical arm of five segments, each .1 m, 4.5, 4.5, 5, 5.5 and 7 cm in radius
  std::vector<Point> joints;
  for (int i = 0; i < 6; ++i) {
    joints.push_back({.5, 0., .5 + .1 * i});
  }
  const std::vector<Point> points{
    {.5 + .05, 0., .55},   // 5 cm from the 4.5 cm capsule
    {.5 + .044, 0., .55},  // 4.4 cm from it
    {.5 + .049, 0., .75},  // 4.9 cm from the 5 cm one
    {.5 + .056, 0., .85},  // 5.6 cm from the 5.5 cm one
    {.5 + .069, 0., .95},  // 6.9 cm from the 7 cm one
    {.5 + .071, 0., .95},  // 7.1 cm from it
  };
  EXPECT_EQ(
    outside_robot(points, joints), (std::vector<bool>{true, false, false, true, false, true}));
}

}  // namespace
