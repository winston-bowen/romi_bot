#include "rosmaster_x3_plus_firmware/battery_low_announcer.hpp"

namespace rosmaster_x3_plus_firmware
{

BatteryLowAnnouncer::BatteryLowAnnouncer(IPhraseSpeaker & speaker, std::uint8_t phrase)
: speaker_{speaker},
  phrase_{phrase},
  low_{false},
  reachable_{true}
{
}

bool BatteryLowAnnouncer::on_battery_low(bool low)
{
  const bool turned_low = low && !low_;
  low_ = low;
  return turned_low && say();
}

bool BatteryLowAnnouncer::on_repeat()
{
  return low_ && say();
}

bool BatteryLowAnnouncer::reachable() const
{
  return reachable_;
}

bool BatteryLowAnnouncer::say()
{
  reachable_ = speaker_.speak(phrase_);
  return reachable_;
}

}  // namespace rosmaster_x3_plus_firmware
