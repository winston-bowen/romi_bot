#include "romi_bot_navigation/geometry.hpp"

#include <limits>

namespace romi_bot_navigation
{

std::vector<Point> transform_points(const std::vector<Point> & points, const Transform & transform)
{
  const Quaternion & q = transform.rotation;
  double r[3][3] = {{1., 0., 0.}, {0., 1., 0.}, {0., 0., 1.}};
  const double norm = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
  if (norm >= std::numeric_limits<double>::epsilon()) {
    const double x = q.x * 2. / norm;
    const double y = q.y * 2. / norm;
    const double z = q.z * 2. / norm;
    r[0][0] = 1. - (y * q.y + z * q.z);
    r[0][1] = y * q.x - z * q.w;
    r[0][2] = z * q.x + y * q.w;
    r[1][0] = y * q.x + z * q.w;
    r[1][1] = 1. - (x * q.x + z * q.z);
    r[1][2] = z * q.y - x * q.w;
    r[2][0] = z * q.x - y * q.w;
    r[2][1] = z * q.y + x * q.w;
    r[2][2] = 1. - (x * q.x + y * q.y);
  }
  std::vector<Point> transformed;
  transformed.reserve(points.size());
  for (const Point & p : points) {
    transformed.push_back(
      {r[0][0] * p.x + r[0][1] * p.y + r[0][2] * p.z + transform.translation.x,
        r[1][0] * p.x + r[1][1] * p.y + r[1][2] * p.z + transform.translation.y,
        r[2][0] * p.x + r[2][1] * p.y + r[2][2] * p.z + transform.translation.z});
  }
  return transformed;
}

}  // namespace romi_bot_navigation
