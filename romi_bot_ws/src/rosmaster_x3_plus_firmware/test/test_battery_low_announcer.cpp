#include "rosmaster_x3_plus_firmware/battery_low_announcer.hpp"

#include <gtest/gtest.h>

#include <vector>

namespace
{

class Speaker final : public rosmaster_x3_plus_firmware::IPhraseSpeaker
{
public:
  bool speak(std::uint8_t phrase) override
  {
    spoken.push_back(phrase);
    return reachable;
  }
  std::vector<std::uint8_t> spoken;
  bool reachable{true};
};

TEST(BatteryLowAnnouncer, SpeaksWhenTheBatteryTurnsLowAndRepeatsWhileLow)
{
  Speaker speaker;
  rosmaster_x3_plus_firmware::BatteryLowAnnouncer announcer{speaker, 0x8B};
  EXPECT_FALSE(announcer.on_repeat());          // not low: quiet
  EXPECT_FALSE(announcer.on_battery_low(false));
  EXPECT_TRUE(announcer.on_battery_low(true));   // turned low
  EXPECT_FALSE(announcer.on_battery_low(true));  // still low: not again at once
  EXPECT_TRUE(announcer.on_repeat());
  EXPECT_FALSE(announcer.on_battery_low(false));
  EXPECT_FALSE(announcer.on_repeat());
  EXPECT_EQ(speaker.spoken, (std::vector<std::uint8_t>{0x8B, 0x8B}));
}

TEST(BatteryLowAnnouncer, NotesAModuleItCannotReach)
{
  Speaker speaker;
  speaker.reachable = false;
  rosmaster_x3_plus_firmware::BatteryLowAnnouncer announcer{speaker, 0x58};
  EXPECT_FALSE(announcer.on_battery_low(true));
  EXPECT_FALSE(announcer.reachable());
  speaker.reachable = true;
  EXPECT_TRUE(announcer.on_repeat());
  EXPECT_TRUE(announcer.reachable());
}

}  // namespace
