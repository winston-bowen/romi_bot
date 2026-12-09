#include "romi_bot_navigation/depth_obstacles.hpp"

#include <rclcpp/rclcpp.hpp>

#include <memory>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<romi_bot_navigation::DepthObstacles>());
  rclcpp::shutdown();
  return 0;
}
