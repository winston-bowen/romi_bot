#include "rosmaster_x3_plus_firmware/voice_alerts.hpp"

#include <rclcpp/rclcpp.hpp>

#include <memory>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rosmaster_x3_plus_firmware::VoiceAlerts>());
  rclcpp::shutdown();
  return 0;
}
