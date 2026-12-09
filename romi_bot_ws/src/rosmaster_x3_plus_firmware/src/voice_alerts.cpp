#include "rosmaster_x3_plus_firmware/voice_alerts.hpp"

#include <chrono>

namespace rosmaster_x3_plus_firmware
{

VoiceAlerts::VoiceAlerts()
: rclcpp::Node{"voice_alerts"},
  port_{declare_parameter<std::string>("port", "/dev/x3_voice")},
  module_{port_},
  announcer_{module_, static_cast<std::uint8_t>(declare_parameter<int>("battery_low_phrase", 0x8B))},
  unreachable_logged_{false},
  battery_low_subscription_{create_subscription<std_msgs::msg::Bool>(
      "/battery/low", rclcpp::QoS{1}.transient_local(),
      [this](const std_msgs::msg::Bool & message) {
        const bool spoke = announcer_.on_battery_low(message.data);
        if (message.data && spoke) {
          RCLCPP_WARN(get_logger(), "battery low");
        }
        report_unreachable(announcer_.reachable());
      })},
  phrase_subscription_{create_subscription<std_msgs::msg::UInt8>(
      "/voice/phrase", 10, [this](const std_msgs::msg::UInt8 & message) {speak(message.data);})},
  repeat_timer_{create_wall_timer(
      std::chrono::duration<double>{declare_parameter<double>("repeat_seconds", 60.0)},
      [this] {
        (void)announcer_.on_repeat();
        report_unreachable(announcer_.reachable());
      })}
{
  RCLCPP_INFO(get_logger(), "voice module on %s; battery low is phrase 0x%02X", port_.c_str(),
    static_cast<unsigned>(get_parameter("battery_low_phrase").as_int()));
}

void VoiceAlerts::speak(std::uint8_t phrase)
{
  report_unreachable(module_.speak(phrase));
}

void VoiceAlerts::report_unreachable(bool reachable)
{
  if (!reachable && !unreachable_logged_) {
    RCLCPP_ERROR(get_logger(), "cannot reach the voice module on %s", port_.c_str());
  }
  unreachable_logged_ = !reachable;
}

}  // namespace rosmaster_x3_plus_firmware
