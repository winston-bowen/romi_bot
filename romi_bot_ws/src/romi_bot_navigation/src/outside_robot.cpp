#include "romi_bot_navigation/outside_robot.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>

namespace romi_bot_navigation
{

namespace
{
// of the capsules from each joint to the next
constexpr double capsule_radii[] = {.045, .045, .05, .055, .07};

Point subtract(const Point & p, const Point & q)
{
  return {p.x - q.x, p.y - q.y, p.z - q.z};
}

double dot(const Point & p, const Point & q)
{
  return p.x * q.x + p.y * q.y + p.z * q.z;
}
}  // namespace

std::vector<bool> outside_robot(
  const std::vector<Point> & points, const std::vector<Point> & joints)
{
  // Fixed decks and electronics, then capsules along the measured arm pose.
  std::vector<bool> keep;
  keep.reserve(points.size());
  for (const Point & p : points) {
    keep.push_back(!(std::abs(p.x) < .18 && std::abs(p.y) < .15 && p.z < .28));
  }
  for (std::size_t i = 0; i + 1 < joints.size() && i < std::size(capsule_radii); ++i) {
    const Point & a = joints[i];
    const Point axis = subtract(joints[i + 1], a);
    const double length_squared = std::max(dot(axis, axis), 1e-9);
    const double radius = capsule_radii[i];
    for (std::size_t j = 0; j < points.size(); ++j) {
      const Point & p = points[j];
      const double u = std::clamp(dot(subtract(p, a), axis) / length_squared, 0., 1.);
      const Point nearest{a.x + u * axis.x, a.y + u * axis.y, a.z + u * axis.z};
      const Point delta = subtract(p, nearest);
      keep[j] = keep[j] && dot(delta, delta) > radius * radius;
    }
  }
  return keep;
}

}  // namespace romi_bot_navigation
