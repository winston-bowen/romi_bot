#pragma once

#include "rosmaster_x3_plus_firmware/board_link.hpp"

#include <hardware_interface/system_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/u_int16.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>

#include <array>
#include <chrono>
#include <memory>
#include <string>
#include <vector>

namespace rosmaster_x3_plus_firmware
{

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

// The real X3 Plus's ros2_control hardware: its wheels, arm, gripper and IMU,
// through the program on its Yahboom driver board (embedded_robotics) over
// the board's USB serial port. What romi_bot_firmware's RomiBotInterface is
// to the Romi's BeagleBone Blue.
//
// The board holds each wheel at the commanded speed itself and moves the
// servos toward their targets no faster than arm_counts_per_second. The arm
// is only commanded once every servo has reported where it is, so it never
// starts from a guessed position.
class RosmasterX3PlusInterface : public hardware_interface::SystemInterface
{
public:
  RosmasterX3PlusInterface();

  CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams & params) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

  // Servo counts <-> joint radians, as Yahboom's Rosmaster_Lib and
  // yahboomcar_bringup convert them. servo is 1..6: arm_joint1..5, grip_joint.
  static double servo_to_joint(int servo, double counts);
  static double joint_to_servo(int servo, double radians);

  // The same, for a servo turned `offset` rad on its horn from where Yahboom's
  // angles put it (the servo_offsets hardware parameter).
  double servo_to_robot_joint(int servo, double counts) const;
  double robot_joint_to_servo(int servo, double radians) const;

private:
  enum class Role { wheel, servo, other };
  struct Joint
  {
    Joint();
    Role role;
    int index;  // the board's motor 0..3 (M1..M4) or servo 1..6
    double command;
    double position;
    double velocity;
    // A servo's position when its velocity was last worked out.
    double previous_position;
  };

  void publish_peripherals();
  void send_wheels();
  void send_arm();
  // /leds: red, green, blue for each LED of the chain, from the first.
  void send_leds(const std_msgs::msg::UInt8MultiArray & message);
  // /oled: up to four lines of text, one a line.
  void send_display(const std_msgs::msg::String & message);

  rclcpp::Logger logger_;
  std::unique_ptr<BoardLink> link_;
  std::string serial_port_;
  std::uint16_t arm_counts_per_second_;
  std::array<double, 6> servo_offsets_;
  // The battery pack's cells, for the board's alarm: sent at activation and
  // again now and then, in case the board restarted.
  std::uint8_t battery_cells_;
  std::chrono::steady_clock::time_point last_battery_config_sent_;
  std::vector<Joint> joints_;
  // The IMU: orientation x, y, z, w (none: the board has no fusion),
  // angular velocity x, y, z, linear acceleration x, y, z.
  std::array<double, 10> imu_;
  bool arm_enabled_;
  // When the servos' velocities were last worked out, by the board's clock.
  std::uint32_t velocity_board_ms_;
  bool have_velocity_sample_;
  std::chrono::steady_clock::time_point last_wheels_sent_;
  std::chrono::steady_clock::time_point last_arm_sent_;
  std::chrono::steady_clock::time_point last_stale_warning_;
  rclcpp::Subscription<std_msgs::msg::UInt16>::SharedPtr buzzer_subscription_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr battery_overrange_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr battery_low_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr key_publisher_;
  rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr key_count_publisher_;
  rclcpp::TimerBase::SharedPtr peripheral_timer_;
  rclcpp::Subscription<std_msgs::msg::UInt8MultiArray>::SharedPtr leds_subscription_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr display_subscription_;
};

}  // namespace rosmaster_x3_plus_firmware
