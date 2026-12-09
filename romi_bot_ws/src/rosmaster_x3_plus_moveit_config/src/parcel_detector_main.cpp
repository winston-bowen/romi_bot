#include "rosmaster_x3_plus_moveit_config/parcel_detector.hpp"

#include <rclcpp/rclcpp.hpp>

#include <memory>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rosmaster_x3_plus_moveit_config::ParcelDetector>());
  rclcpp::shutdown();
  return 0;
}
