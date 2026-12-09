#pragma once

#include "rosmaster_x3_plus_firmware/i_phrase_speaker.hpp"

#include <cstdint>
#include <string>

namespace rosmaster_x3_plus_firmware
{

// Yahboom's voice module (ASR-TTS: a CI1302 voice chip behind a CH340 USB serial
// port, its switch on the STC serial side): a phrase built into its firmware is
// AA 55 FF <ID> FB at 115200 baud. The port is opened when first needed and
// again after an error, so the module may come and go.
class VoiceModule final : public IPhraseSpeaker
{
public:
  explicit VoiceModule(std::string port);
  ~VoiceModule() override;
  VoiceModule(const VoiceModule &) = delete;
  VoiceModule & operator=(const VoiceModule &) = delete;

  bool speak(std::uint8_t phrase) override;

private:
  bool open();
  void close();

  std::string port_;
  int fd_;
};

}  // namespace rosmaster_x3_plus_firmware
