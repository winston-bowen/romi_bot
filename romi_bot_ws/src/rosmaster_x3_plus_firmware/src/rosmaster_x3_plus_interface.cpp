#include "rosmaster_x3_plus_firmware/rosmaster_x3_plus_interface.hpp"

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>

#include <algorithm>
#include <cmath>
#include <map>
#include <sstream>
#include <thread>

namespace rosmaster_x3_plus_firmware
{

namespace
{
constexpr double pi = 3.14159265358979323846;
// Yahboom's 1:30 motors with 11-line Hall encoders: 1320 counts a wheel turn.
constexpr double counts_per_revolution = 1320.0;
// ICM-20948 at its reset ranges: +-2 g, +-250 degrees/s.
constexpr double accel_counts_per_g = 16384.0;
constexpr double gyro_counts_per_degree_per_second = 131.0;
constexpr double standard_gravity = 9.80665;

constexpr auto wheel_period = std::chrono::milliseconds{20};
constexpr auto arm_period = std::chrono::milliseconds{40};
constexpr auto state_wait = std::chrono::seconds{3};
constexpr auto stale_after = std::chrono::milliseconds{500};
// The board moves the servos in 40 ms steps: their velocities are worked out
// over at least two of them.
constexpr std::uint32_t servo_velocity_window_ms = 80;

// The board's motors M1..M4 (0..3) as wired on this robot: rear right, front right, front left, rear left (not
// Yahboom's documented left front, left rear, right front, right rear). The board turns each forward for a positive
// speed (embedded_robotics' X3PlusWheels).
const std::map<std::string, int> wheel_motors{
  {"rear_right_wheel_joint", 0}, {"front_right_wheel_joint", 1},
  {"front_left_wheel_joint", 2}, {"rear_left_wheel_joint", 3}};
const std::map<std::string, int> servos{
  {"arm_joint1", 1}, {"arm_joint2", 2}, {"arm_joint3", 3},
  {"arm_joint4", 4}, {"arm_joint5", 5}, {"grip_joint", 6}};

double degrees(double radians) {return radians * 180.0 / pi;}
double radians(double degrees) {return degrees * pi / 180.0;}

std::uint8_t byte(int value, int shift) {return static_cast<std::uint8_t>((value >> shift) & 0xFF);}
}  // namespace

RosmasterX3PlusInterface::Joint::Joint()
: role{Role::other}, index{0}, command{0.0}, position{0.0}, velocity{0.0}, previous_position{0.0}
{
}

RosmasterX3PlusInterface::RosmasterX3PlusInterface()
: logger_{rclcpp::get_logger("RosmasterX3PlusInterface")},
  link_{},
  serial_port_{},
  arm_counts_per_second_{120},
  servo_offsets_{},
  battery_cells_{4},
  last_battery_config_sent_{},
  joints_{},
  imu_{0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
  arm_enabled_{false},
  velocity_board_ms_{0},
  have_velocity_sample_{false},
  last_wheels_sent_{},
  last_arm_sent_{},
  last_stale_warning_{},
  leds_subscription_{},
  display_subscription_{}
{
}

double RosmasterX3PlusInterface::servo_to_joint(int servo, double counts)
{
  if (servo >= 1 && servo <= 4) {
    const double servo_degrees = 180.0 - (counts - 900.0) * 180.0 / 2200.0;
    return radians(servo_degrees - 90.0);
  }
  if (servo == 5) {
    const double servo_degrees = (counts - 380.0) * 270.0 / 3320.0;
    return radians(servo_degrees - 90.0);
  }
  // The gripper: servo 30..180 degrees is grip 90..180 degrees, less 180.
  const double servo_degrees = (counts - 900.0) * 180.0 / 2200.0;
  const double grip_degrees = 90.0 + (servo_degrees - 30.0) * 90.0 / 150.0;
  return radians(grip_degrees - 180.0);
}

double RosmasterX3PlusInterface::joint_to_servo(int servo, double joint)
{
  if (servo >= 1 && servo <= 4) {
    const double servo_degrees = degrees(joint) + 90.0;
    return 900.0 + (180.0 - servo_degrees) * 2200.0 / 180.0;
  }
  if (servo == 5) {
    const double servo_degrees = degrees(joint) + 90.0;
    return 380.0 + servo_degrees * 3320.0 / 270.0;
  }
  const double grip_degrees = degrees(joint) + 180.0;
  const double servo_degrees = 30.0 + (grip_degrees - 90.0) * 150.0 / 90.0;
  return 900.0 + servo_degrees * 2200.0 / 180.0;
}

double RosmasterX3PlusInterface::servo_to_robot_joint(int servo, double counts) const
{
  return servo_to_joint(servo, counts) - servo_offsets_[servo - 1];
}

double RosmasterX3PlusInterface::robot_joint_to_servo(int servo, double radians) const
{
  return joint_to_servo(servo, radians + servo_offsets_[servo - 1]);
}

CallbackReturn RosmasterX3PlusInterface::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  const auto & parameters = info_.hardware_parameters;
  serial_port_ = parameters.count("serial_port") ? parameters.at("serial_port")
                                                 : "/dev/x3_board";
  if (parameters.count("arm_counts_per_second")) {
    arm_counts_per_second_ =
      static_cast<std::uint16_t>(std::clamp(std::stoi(parameters.at("arm_counts_per_second")), 1, 300));
  }
  if (parameters.count("battery_cells")) {
    const int cells = std::stoi(parameters.at("battery_cells"));
    if (cells != 3 && cells != 4) {
      RCLCPP_ERROR(logger_, "battery_cells must be 3 or 4, not %d", cells);
      return CallbackReturn::ERROR;
    }
    battery_cells_ = static_cast<std::uint8_t>(cells);
  }
  if (parameters.count("servo_offsets")) {
    std::istringstream offsets{parameters.at("servo_offsets")};
    for (double & offset : servo_offsets_) {
      offsets >> offset;
    }
  }
  joints_.resize(info_.joints.size());
  for (std::size_t index = 0; index < info_.joints.size(); ++index) {
    const std::string & name = info_.joints[index].name;
    if (wheel_motors.count(name)) {
      joints_[index].role = Role::wheel;
      joints_[index].index = wheel_motors.at(name);
    } else if (servos.count(name)) {
      joints_[index].role = Role::servo;
      joints_[index].index = servos.at(name);
    }
  }
  link_ = std::make_unique<BoardLink>(serial_port_, [this](const std::string & line) {
      RCLCPP_INFO(logger_, "board: %s", line.c_str());
    });
  // The LEDs: anything may publish their colours, which go to the board as they come.
  if (auto node = get_node()) {
    leds_subscription_ = node->create_subscription<std_msgs::msg::UInt8MultiArray>(
      "/leds", 10, [this](const std_msgs::msg::UInt8MultiArray & message) {send_leds(message);});
    buzzer_subscription_ = node->create_subscription<std_msgs::msg::UInt16>(
      "/buzzer", 10, [this](const std_msgs::msg::UInt16 & command) {
        if (link_) {
          const auto duration = std::min<int>(command.data, 5000);
          link_->send(message::buzzer, {byte(duration, 0), byte(duration, 8)});
        }
      });
    battery_publisher_ = node->create_publisher<sensor_msgs::msg::BatteryState>("/battery_state", 10);
    battery_overrange_publisher_ = node->create_publisher<std_msgs::msg::Bool>("/battery/overrange", 10);
    // Latched: whoever subscribes later (the voice alerts) hears the current state.
    battery_low_publisher_ = node->create_publisher<std_msgs::msg::Bool>(
      "/battery/low", rclcpp::QoS{1}.transient_local());
    key_publisher_ = node->create_publisher<std_msgs::msg::Bool>("/key1/pressed", 10);
    key_count_publisher_ = node->create_publisher<std_msgs::msg::UInt32>("/key1/press_count", 10);
    peripheral_timer_ = node->create_wall_timer(std::chrono::milliseconds{100},
      [this] {publish_peripherals();});
    // Latched, so the text written before this started is shown too.
    display_subscription_ = node->create_subscription<std_msgs::msg::String>(
      "/oled", rclcpp::QoS{1}.transient_local(),
      [this](const std_msgs::msg::String & message) {send_display(message);});
  }
  RCLCPP_INFO(logger_, "the board on %s, arm at most %u servo counts/s, servo offsets %.3f %.3f %.3f %.3f %.3f %.3f rad",
    serial_port_.c_str(), arm_counts_per_second_, servo_offsets_[0], servo_offsets_[1], servo_offsets_[2],
    servo_offsets_[3], servo_offsets_[4], servo_offsets_[5]);
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> RosmasterX3PlusInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> interfaces;
  for (std::size_t index = 0; index < info_.joints.size(); ++index) {
    const std::string & name = info_.joints[index].name;
    interfaces.emplace_back(name, hardware_interface::HW_IF_POSITION, &joints_[index].position);
    interfaces.emplace_back(name, hardware_interface::HW_IF_VELOCITY, &joints_[index].velocity);
  }
  for (const auto & sensor : info_.sensors) {
    const std::array<const char *, 10> names{
      "orientation.x", "orientation.y", "orientation.z", "orientation.w",
      "angular_velocity.x", "angular_velocity.y", "angular_velocity.z",
      "linear_acceleration.x", "linear_acceleration.y", "linear_acceleration.z"};
    for (std::size_t index = 0; index < names.size(); ++index) {
      interfaces.emplace_back(sensor.name, names[index], &imu_[index]);
    }
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface> RosmasterX3PlusInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> interfaces;
  for (std::size_t index = 0; index < info_.joints.size(); ++index) {
    if (joints_[index].role == Role::wheel) {
      interfaces.emplace_back(info_.joints[index].name, hardware_interface::HW_IF_VELOCITY,
        &joints_[index].command);
    } else if (joints_[index].role == Role::servo) {
      interfaces.emplace_back(info_.joints[index].name, hardware_interface::HW_IF_POSITION,
        &joints_[index].command);
    }
  }
  return interfaces;
}

CallbackReturn RosmasterX3PlusInterface::on_activate(const rclcpp_lifecycle::State &)
{
  if (!link_->open()) {
    RCLCPP_ERROR(logger_, "cannot open %s", serial_port_.c_str());
    return CallbackReturn::ERROR;
  }
  // The board reports once it hears from the host: keep the wheels braked and
  // ask the arm where it is (targets of 0 move no servo, but make the board
  // read every servo's position), until it says.
  const auto give_up = std::chrono::steady_clock::now() + state_wait;
  std::optional<BoardState> state;
  while (std::chrono::steady_clock::now() < give_up) {
    for (auto & joint : joints_) {
      joint.command = joint.role == Role::wheel ? 0.0 : std::nan("");
    }
    send_wheels();
    link_->send(message::arm_targets, std::vector<std::uint8_t>(14, 0));
    std::this_thread::sleep_for(std::chrono::milliseconds{100});
    state = link_->latest();
    if (state && (state->flags & message::arm_known)) {
      break;
    }
  }
  if (!state) {
    RCLCPP_ERROR(logger_, "no state from the board on %s: is its program running?", serial_port_.c_str());
    link_->close();
    return CallbackReturn::ERROR;
  }
  arm_enabled_ = (state->flags & message::arm_known) != 0;
  if (!arm_enabled_) {
    RCLCPP_ERROR(logger_,
      "the arm's servos did not all answer (is the battery switched on?): the arm is not commanded "
      "until this hardware is activated again");
  }
  RCLCPP_INFO(logger_, "board battery %.2f V; a %us pack for its low-battery alarm",
    state->battery_millivolts / 1000.0, static_cast<unsigned>(battery_cells_));
  link_->send(message::battery_config, {battery_cells_});
  last_battery_config_sent_ = std::chrono::steady_clock::now();
  // Start from where everything is: the controllers take their first
  // positions from the states.
  (void)read(rclcpp::Time{}, rclcpp::Duration{0, 0});
  for (auto & joint : joints_) {
    joint.command = joint.role == Role::wheel ? 0.0 : joint.position;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn RosmasterX3PlusInterface::on_deactivate(const rclcpp_lifecycle::State &)
{
  for (auto & joint : joints_) {
    if (joint.role == Role::wheel) {
      joint.command = 0.0;
    }
  }
  send_wheels();
  // Stopping the messages lets the board's command lifetimes run out: the
  // wheels brake and the arm holds where it is.
  link_->close();
  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type RosmasterX3PlusInterface::read(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  const std::optional<BoardState> state = link_->latest();
  if (!state) {
    return hardware_interface::return_type::OK;
  }
  const auto now = std::chrono::steady_clock::now();
  if (now - state->received_at > stale_after && now - last_stale_warning_ > std::chrono::seconds{2}) {
    last_stale_warning_ = now;
    RCLCPP_WARN(logger_, "no state from the board for %.1f s",
      std::chrono::duration<double>(now - state->received_at).count());
  }
  for (auto & joint : joints_) {
    if (joint.role == Role::wheel) {
      joint.position = state->encoder_counts[joint.index] * 2.0 * pi / counts_per_revolution;
      joint.velocity = state->wheel_milliradians_per_second[joint.index] / 1000.0;
    } else if (joint.role == Role::servo) {
      joint.position = servo_to_robot_joint(joint.index, state->servo_positions[joint.index - 1]);
    }
  }
  // The servos report no speed: it is worked out from how their positions
  // change (the gripper's controller takes a still gripper as stalled).
  const std::uint32_t elapsed_ms = state->board_milliseconds - velocity_board_ms_;
  if (!have_velocity_sample_ || elapsed_ms >= servo_velocity_window_ms) {
    for (auto & joint : joints_) {
      if (joint.role == Role::servo) {
        joint.velocity = have_velocity_sample_ ?
          (joint.position - joint.previous_position) * 1000.0 / elapsed_ms : 0.0;
        joint.previous_position = joint.position;
      }
    }
    velocity_board_ms_ = state->board_milliseconds;
    have_velocity_sample_ = true;
  }
  // The fingers follow grip_joint.
  for (const auto & mimic : info_.mimic_joints) {
    joints_[mimic.joint_index].position =
      mimic.multiplier * joints_[mimic.mimicked_joint_index].position + mimic.offset;
  }
  for (int axis = 0; axis < 3; ++axis) {
    imu_[4 + axis] = radians(state->imu[3 + axis] / gyro_counts_per_degree_per_second);
    imu_[7 + axis] = state->imu[axis] / accel_counts_per_g * standard_gravity;
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type RosmasterX3PlusInterface::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  const auto now = std::chrono::steady_clock::now();
  if (now - last_wheels_sent_ >= wheel_period) {
    last_wheels_sent_ = now;
    send_wheels();
  }
  if (arm_enabled_ && now - last_arm_sent_ >= arm_period) {
    last_arm_sent_ = now;
    send_arm();
  }
  return hardware_interface::return_type::OK;
}

void RosmasterX3PlusInterface::publish_peripherals()
{
  if (!link_) {
    return;
  }
  const auto now = std::chrono::steady_clock::now();
  if (last_battery_config_sent_ != std::chrono::steady_clock::time_point{} &&
    now - last_battery_config_sent_ >= std::chrono::seconds{5})
  {
    link_->send(message::battery_config, {battery_cells_});
    last_battery_config_sent_ = now;
  }
  const auto state = link_->latest();
  if (state && now - state->received_at <= stale_after) {
    sensor_msgs::msg::BatteryState battery;
    battery.header.stamp = get_node()->now();
    battery.header.frame_id = "base_link";
    const bool known = (state->flags & message::battery_status_known) != 0;
    const bool valid = known && (state->flags & message::battery_valid) != 0;
    const bool overrange = (state->flags & message::battery_overrange) != 0;
    // Legacy firmware has no validity bits. Unknown or saturated ADC readings
    // cannot supply a pack voltage or state of charge.
    battery.voltage = valid && !overrange ? state->battery_millivolts / 1000.0F : std::nanf("");
    battery.temperature = battery.current = battery.charge = battery.capacity =
      battery.design_capacity = battery.percentage = std::nanf("");
    battery.present = valid;
    battery.power_supply_technology = sensor_msgs::msg::BatteryState::POWER_SUPPLY_TECHNOLOGY_LIPO;
    battery_publisher_->publish(battery);
    if (known) {
      std_msgs::msg::Bool clipped;
      clipped.data = overrange;
      battery_overrange_publisher_->publish(clipped);
      std_msgs::msg::Bool low;
      low.data = (state->flags & message::battery_low) != 0;
      battery_low_publisher_->publish(low);
    }
  }
  const auto key = link_->latest_key();
  if (key && now - key->received_at <= stale_after) {
    std_msgs::msg::Bool pressed;
    pressed.data = key->pressed;
    key_publisher_->publish(pressed);
    std_msgs::msg::UInt32 count;
    count.data = key->press_count;
    key_count_publisher_->publish(count);
  }
}

void RosmasterX3PlusInterface::send_wheels()
{
  std::array<int, 4> speeds{};
  for (const auto & joint : joints_) {
    if (joint.role == Role::wheel && std::isfinite(joint.command)) {
      speeds[joint.index] =
        static_cast<int>(std::lround(std::clamp(joint.command * 1000.0, -32767.0, 32767.0)));
    }
  }
  std::vector<std::uint8_t> payload;
  for (const int speed : speeds) {
    payload.push_back(byte(speed, 0));
    payload.push_back(byte(speed, 8));
  }
  link_->send(message::wheel_speeds, payload);
}

void RosmasterX3PlusInterface::send_leds(const std_msgs::msg::UInt8MultiArray & message)
{
  const std::size_t count = std::min<std::size_t>(message.data.size() / 3, 255);
  if (count == 0 || !link_) {
    return;
  }
  for (std::size_t first = 0; first < count; first += message::leds_per_message) {
    const std::size_t chunk = std::min(message::leds_per_message, count - first);
    std::vector<std::uint8_t> payload{static_cast<std::uint8_t>(count), static_cast<std::uint8_t>(first)};
    payload.insert(payload.end(), message.data.begin() + static_cast<std::ptrdiff_t>(first * 3),
      message.data.begin() + static_cast<std::ptrdiff_t>((first + chunk) * 3));
    link_->send(message::leds, payload);
  }
}

void RosmasterX3PlusInterface::send_display(const std_msgs::msg::String & message)
{
  if (!link_) {
    return;
  }
  std::istringstream text{message.data};
  for (std::size_t line = 1; line <= message::display_lines; ++line) {
    std::string content;
    std::getline(text, content);  // a line beyond the text is blank, which clears it
    std::vector<std::uint8_t> payload{static_cast<std::uint8_t>(line)};
    for (const char character : content.substr(0, message::display_columns)) {
      payload.push_back(character >= ' ' && character <= '~' ? static_cast<std::uint8_t>(character) : '?');
    }
    link_->send(message::display_text, payload);
  }
}

void RosmasterX3PlusInterface::send_arm()
{
  std::array<int, 6> targets{};  // 0 leaves a servo where it is
  for (const auto & joint : joints_) {
    if (joint.role == Role::servo && std::isfinite(joint.command)) {
      targets[joint.index - 1] = static_cast<int>(
        std::lround(std::clamp(robot_joint_to_servo(joint.index, joint.command), 96.0, 4000.0)));
    }
  }
  std::vector<std::uint8_t> payload;
  for (const int target : targets) {
    payload.push_back(byte(target, 0));
    payload.push_back(byte(target, 8));
  }
  payload.push_back(byte(arm_counts_per_second_, 0));
  payload.push_back(byte(arm_counts_per_second_, 8));
  link_->send(message::arm_targets, payload);
}

}  // namespace rosmaster_x3_plus_firmware

PLUGINLIB_EXPORT_CLASS(rosmaster_x3_plus_firmware::RosmasterX3PlusInterface, hardware_interface::SystemInterface)
