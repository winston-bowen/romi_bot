#include "rosmaster_x3_plus_firmware/voice_module.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <array>
#include <utility>

namespace rosmaster_x3_plus_firmware
{

VoiceModule::VoiceModule(std::string port)
: port_{std::move(port)},
  fd_{-1}
{
}

VoiceModule::~VoiceModule()
{
  close();
}

bool VoiceModule::open()
{
  fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY);
  if (fd_ < 0) {
    return false;
  }
  termios attributes{};
  if (tcgetattr(fd_, &attributes) != 0) {
    close();
    return false;
  }
  cfmakeraw(&attributes);
  attributes.c_cflag |= CLOCAL | CREAD;
  cfsetispeed(&attributes, B115200);
  cfsetospeed(&attributes, B115200);
  if (tcsetattr(fd_, TCSANOW, &attributes) != 0) {
    close();
    return false;
  }
  return true;
}

void VoiceModule::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool VoiceModule::speak(std::uint8_t phrase)
{
  if (fd_ < 0 && !open()) {
    return false;
  }
  const std::array<std::uint8_t, 5> frame{0xAA, 0x55, 0xFF, phrase, 0xFB};
  if (::write(fd_, frame.data(), frame.size()) != static_cast<ssize_t>(frame.size())) {
    close();  // opened again next time
    return false;
  }
  return true;
}

}  // namespace rosmaster_x3_plus_firmware
