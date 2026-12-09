#pragma once

#include "romi_bot_navigation/geometry.hpp"

#include <vector>

namespace romi_bot_navigation
{

// Which of the points, in base_footprint, are not the robot: outside its fixed
// decks and electronics and outside capsules along the arm, whose joints (the
// arm's links in order, ending with the gripper) are given in base_footprint.
std::vector<bool> outside_robot(
  const std::vector<Point> & points, const std::vector<Point> & joints);

}  // namespace romi_bot_navigation
