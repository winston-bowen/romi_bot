#pragma once

#include "rosmaster_x3_plus_firmware/i_phrase_speaker.hpp"

#include <cstdint>

namespace rosmaster_x3_plus_firmware
{

// Says the battery-low phrase when the battery turns low, and again at every
// repeat while it stays low. No ROS here: the node feeds it.
class BatteryLowAnnouncer
{
public:
  BatteryLowAnnouncer(IPhraseSpeaker & speaker, std::uint8_t phrase);

  // From /battery/low. True when it spoke (the battery has just turned low).
  bool on_battery_low(bool low);
  // Every repeat period. True when it spoke.
  bool on_repeat();
  // False when the last phrase could not be sent.
  bool reachable() const;

private:
  bool say();

  IPhraseSpeaker & speaker_;
  std::uint8_t phrase_;
  bool low_;
  bool reachable_;
};

}  // namespace rosmaster_x3_plus_firmware
