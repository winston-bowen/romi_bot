#pragma once

#include <vector>

namespace romi_bot_navigation
{

// Metres (value-initialize it: Point point{}).
struct Point
{
  double x;
  double y;
  double z;
};

struct Quaternion
{
  double x;
  double y;
  double z;
  double w;
};

// A frame's pose in another frame.
struct Transform
{
  Point translation;
  Quaternion rotation;
};

// Points given in a frame, in the frame that `transform` is that frame's pose in.
std::vector<Point> transform_points(const std::vector<Point> & points, const Transform & transform);

}  // namespace romi_bot_navigation
