#pragma once

#include <cstdint>

namespace rosmaster_x3_plus_firmware
{

// Something that speaks phrases built in by ID: Yahboom's voice module.
class IPhraseSpeaker
{
public:
  virtual ~IPhraseSpeaker() = default;
  // False when the phrase could not be sent.
  virtual bool speak(std::uint8_t phrase) = 0;
};

}  // namespace rosmaster_x3_plus_firmware
