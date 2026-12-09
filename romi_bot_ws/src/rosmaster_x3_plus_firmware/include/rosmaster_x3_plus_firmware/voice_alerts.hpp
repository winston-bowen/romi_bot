#pragma once

#include "rosmaster_x3_plus_firmware/battery_low_announcer.hpp"
#include "rosmaster_x3_plus_firmware/voice_module.hpp"

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/u_int8.hpp>

namespace rosmaster_x3_plus_firmware
{

// Spoken alerts on Yahboom's voice module, which speaks only phrases built into
// its firmware, by ID (config/voice_phrases_factory.json lists this robot's).
//   /battery/low (std_msgs/Bool, latched by the X3 Plus's hardware interface):
//       battery_low_phrase when it turns on, and every repeat_seconds while on.
//   /voice/phrase (std_msgs/UInt8): that phrase ID, for anything else to say.
// Parameters: port (/dev/x3_voice), battery_low_phrase (0x8B: a phrase to add
// to the module's firmware; its factory firmware has none), repeat_seconds (60).
class VoiceAlerts final : public rclcpp::Node
{
public:
  VoiceAlerts();

private:
  void speak(std::uint8_t phrase);
  void report_unreachable(bool reachable);

  std::string port_;
  VoiceModule module_;
  BatteryLowAnnouncer announcer_;
  bool unreachable_logged_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr battery_low_subscription_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr phrase_subscription_;
  rclcpp::TimerBase::SharedPtr repeat_timer_;
};

}  // namespace rosmaster_x3_plus_firmware
