#include "rosmaster_x3_plus_firmware/board_link.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <utility>

namespace rosmaster_x3_plus_firmware
{

namespace
{
constexpr std::uint8_t start1 = 0xA5;
constexpr std::uint8_t start2 = 0x5A;
constexpr std::uint8_t version = 1;
constexpr std::size_t header_bytes = 6;  // start1 start2 version type sequence length
constexpr std::size_t crc_bytes = 2;
constexpr std::size_t maximum_payload = 64;
constexpr std::size_t state_bytes = 4 + 4 * 4 + 4 * 2 + 6 * 2 + 6 * 2 + 2 + 1;

std::uint16_t u16(const std::uint8_t * bytes)
{
  return static_cast<std::uint16_t>(bytes[0] | (bytes[1] << 8));
}
std::uint32_t u32(const std::uint8_t * bytes)
{
  return static_cast<std::uint32_t>(u16(bytes)) | (static_cast<std::uint32_t>(u16(bytes + 2)) << 16);
}
}  // namespace

BoardLink::BoardLink(std::string port, TextCallback on_text)
: port_{std::move(port)},
  on_text_{std::move(on_text)},
  descriptor_{-1},
  running_{false},
  sequence_{0},
  state_{}
{
}

BoardLink::~BoardLink()
{
  close();
}

bool BoardLink::open()
{
  close();
  descriptor_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC);
  if (descriptor_ < 0) {
    return false;
  }
  termios settings{};
  if (tcgetattr(descriptor_, &settings) != 0) {
    close();
    return false;
  }
  cfmakeraw(&settings);
  cfsetispeed(&settings, B115200);
  cfsetospeed(&settings, B115200);
  settings.c_cflag |= CLOCAL | CREAD;
  settings.c_cflag &= ~(CSTOPB | CRTSCTS);
  settings.c_cc[VMIN] = 0;
  settings.c_cc[VTIME] = 0;
  if (tcsetattr(descriptor_, TCSANOW, &settings) != 0) {
    close();
    return false;
  }
  tcflush(descriptor_, TCIOFLUSH);
  {
    const std::lock_guard<std::mutex> guard{state_mutex_};
    state_.reset();
    key_state_.reset();
  }
  buffer_.clear();
  text_.clear();
  running_ = true;
  reader_ = std::thread{[this] { read_loop(); }};
  return true;
}

void BoardLink::close()
{
  running_ = false;
  if (reader_.joinable()) {
    reader_.join();
  }
  const std::lock_guard<std::mutex> guard{write_mutex_};
  if (descriptor_ >= 0) {
    ::close(descriptor_);
    descriptor_ = -1;
  }
}

std::uint16_t BoardLink::crc16(const std::uint8_t * data, std::size_t length)
{
  std::uint16_t crc = 0xFFFF;
  for (std::size_t index = 0; index < length; ++index) {
    crc = static_cast<std::uint16_t>(crc ^ (data[index] << 8));
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000) ? static_cast<std::uint16_t>((crc << 1) ^ 0x1021)
                           : static_cast<std::uint16_t>(crc << 1);
    }
  }
  return crc;
}

std::vector<std::uint8_t> BoardLink::frame(
  std::uint8_t type, std::uint8_t sequence, const std::vector<std::uint8_t> & payload)
{
  std::vector<std::uint8_t> bytes{start1, start2, version, type, sequence,
    static_cast<std::uint8_t>(payload.size())};
  bytes.insert(bytes.end(), payload.begin(), payload.end());
  const std::uint16_t crc = crc16(bytes.data() + 2, bytes.size() - 2);
  bytes.push_back(static_cast<std::uint8_t>(crc & 0xFF));
  bytes.push_back(static_cast<std::uint8_t>(crc >> 8));
  return bytes;
}

bool BoardLink::send(std::uint8_t type, const std::vector<std::uint8_t> & payload)
{
  const std::lock_guard<std::mutex> guard{write_mutex_};
  if (!running_ || payload.size() > maximum_payload) {
    return false;
  }
  const std::vector<std::uint8_t> bytes = frame(type, sequence_++, payload);
  std::size_t written = 0;
  while (written < bytes.size()) {
    const ssize_t result = ::write(descriptor_, bytes.data() + written, bytes.size() - written);
    if (result < 0) {
      if (errno == EINTR || errno == EAGAIN) {
        continue;
      }
      return false;
    }
    written += static_cast<std::size_t>(result);
  }
  return true;
}

std::optional<BoardState> BoardLink::latest() const
{
  const std::lock_guard<std::mutex> guard{state_mutex_};
  return state_;
}

void BoardLink::read_loop()
{
  std::array<std::uint8_t, 512> chunk{};
  while (running_) {
    pollfd waiting{descriptor_, POLLIN, 0};
    const int ready = ::poll(&waiting, 1, 100);
    if (ready <= 0) {
      continue;
    }
    const ssize_t count = ::read(descriptor_, chunk.data(), chunk.size());
    if (count <= 0) {
      continue;
    }
    buffer_.insert(buffer_.end(), chunk.begin(), chunk.begin() + count);
    parse();
  }
}

void BoardLink::parse()
{
  std::size_t index = 0;
  while (index < buffer_.size()) {
    if (buffer_[index] != start1) {
      // Console text.
      const char character = static_cast<char>(buffer_[index++]);
      if (character == '\n') {
        if (!text_.empty() && on_text_) {
          on_text_(text_);
        }
        text_.clear();
      } else if (character != '\r' && text_.size() < 512) {
        text_.push_back(character);
      }
      continue;
    }
    if (buffer_.size() - index < header_bytes) {
      break;  // wait for the rest of the header
    }
    if (buffer_[index + 1] != start2 || buffer_[index + 2] != version ||
      buffer_[index + 5] > maximum_payload)
    {
      ++index;  // a stray start byte in the text
      continue;
    }
    const std::size_t length = buffer_[index + 5];
    if (buffer_.size() - index < header_bytes + length + crc_bytes) {
      break;  // wait for the rest of the frame
    }
    const std::uint8_t * body = buffer_.data() + index + 2;
    const std::uint16_t received = u16(body + 4 + length);
    if (crc16(body, 4 + length) != received) {
      ++index;
      continue;
    }
    on_frame(body[1], body + 4, length);
    index += header_bytes + length + crc_bytes;
  }
  buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(index));
}

std::optional<KeyState> BoardLink::latest_key() const
{
  const std::lock_guard<std::mutex> guard{state_mutex_};
  return key_state_;
}

void BoardLink::on_frame(std::uint8_t type, const std::uint8_t * payload, std::size_t length)
{
  if (type == message::key_state && length == 5 && payload[4] <= 1) {
    const std::lock_guard<std::mutex> guard{state_mutex_};
    key_state_ = KeyState{u32(payload), payload[4] != 0, std::chrono::steady_clock::now()};
    return;
  }
  if (type != message::state || length != state_bytes) {
    return;
  }
  BoardState state{};
  const std::uint8_t * field = payload;
  state.board_milliseconds = u32(field);
  field += 4;
  for (auto & count : state.encoder_counts) {
    count = static_cast<std::int32_t>(u32(field));
    field += 4;
  }
  for (auto & speed : state.wheel_milliradians_per_second) {
    speed = static_cast<std::int16_t>(u16(field));
    field += 2;
  }
  for (auto & value : state.imu) {
    value = static_cast<std::int16_t>(u16(field));
    field += 2;
  }
  for (auto & position : state.servo_positions) {
    position = u16(field);
    field += 2;
  }
  state.battery_millivolts = u16(field);
  field += 2;
  state.flags = *field;
  state.received_at = std::chrono::steady_clock::now();
  const std::lock_guard<std::mutex> guard{state_mutex_};
  state_ = state;
}

}  // namespace rosmaster_x3_plus_firmware
