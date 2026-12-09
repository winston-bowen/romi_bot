#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace rosmaster_x3_plus_firmware
{

// The board's messages (embedded_robotics robot/HostLink/RobotMessages.hpp),
// carried in its HostLink frames:
//
//   A5 5A | version 1 | type | sequence | length | payload | CRC-16/CCITT-FALSE (LE)
//
// on the console UART, among the console's text.
namespace message
{
constexpr std::uint8_t wheel_speeds = 0x10;
constexpr std::uint8_t arm_targets = 0x11;
constexpr std::uint8_t arm_torque = 0x12;
constexpr std::uint8_t leds = 0x13;
constexpr std::size_t leds_per_message = 20;
constexpr std::uint8_t display_text = 0x14;
constexpr std::size_t display_lines = 4;
constexpr std::size_t display_columns = 21;
constexpr std::uint8_t state = 0x90;
constexpr std::uint8_t buzzer = 0x15;
// The battery pack's cells, 3 or 4, for the board's low-battery alarm (it assumes 4).
constexpr std::uint8_t battery_config = 0x16;
constexpr std::uint8_t key_state = 0x91;
constexpr std::uint8_t battery_valid = 0x08;
constexpr std::uint8_t battery_overrange = 0x10;
constexpr std::uint8_t battery_status_known = 0x20;
constexpr std::uint8_t battery_low = 0x40;  // the board's alarm is beeping

constexpr std::uint8_t drive_active = 0x01;
constexpr std::uint8_t arm_following = 0x02;
constexpr std::uint8_t arm_known = 0x04;
}  // namespace message

// What the board last reported (value-initialize it: BoardState state{}).
struct BoardState
{
  std::uint32_t board_milliseconds;
  std::array<std::int32_t, 4> encoder_counts;
  std::array<std::int16_t, 4> wheel_milliradians_per_second;
  // ICM-20948 counts: accelerometer x, y, z, gyroscope x, y, z.
  std::array<std::int16_t, 6> imu;
  std::array<std::uint16_t, 6> servo_positions;
  std::uint16_t battery_millivolts;
  std::uint8_t flags;
  std::chrono::steady_clock::time_point received_at;
};

struct KeyState
{
  std::uint32_t press_count;
  bool pressed;
  std::chrono::steady_clock::time_point received_at;
};

// The board's serial port: frames to it, and its State reports and console
// text from it, on a thread of its own.
class BoardLink
{
public:
  using TextCallback = std::function<void(const std::string & line)>;

  BoardLink(std::string port, TextCallback on_text);
  ~BoardLink();
  BoardLink(const BoardLink &) = delete;
  BoardLink & operator=(const BoardLink &) = delete;

  // Opens the port (115200 8N1, raw) and starts reading. False when it
  // cannot be opened.
  bool open();
  void close();

  // Sends one frame. False when the port is not open or the write failed.
  bool send(std::uint8_t type, const std::vector<std::uint8_t> & payload);

  // The latest State, if one has come since open().
  std::optional<BoardState> latest() const;
  std::optional<KeyState> latest_key() const;

  static std::uint16_t crc16(const std::uint8_t * data, std::size_t length);
  static std::vector<std::uint8_t> frame(
    std::uint8_t type, std::uint8_t sequence, const std::vector<std::uint8_t> & payload);

private:
  void read_loop();
  // Takes whole frames and text lines off the front of buffer_.
  void parse();
  void on_frame(std::uint8_t type, const std::uint8_t * payload, std::size_t length);

  const std::string port_;
  const TextCallback on_text_;
  int descriptor_;
  std::atomic<bool> running_;
  std::thread reader_;
  std::mutex write_mutex_;
  std::uint8_t sequence_;
  std::vector<std::uint8_t> buffer_;
  std::string text_;
  mutable std::mutex state_mutex_;
  std::optional<BoardState> state_;
  std::optional<KeyState> key_state_;
};

}  // namespace rosmaster_x3_plus_firmware
