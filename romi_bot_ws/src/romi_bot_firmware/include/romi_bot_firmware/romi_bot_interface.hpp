#pragma once

#include <rclcpp/rclcpp.hpp>
#include <hardware_interface/system_interface.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>

#include "MotorCommandInterface.hpp"
#include "MotorSpeedData.hpp"
#include "beagle_bone_interface.hpp"
#include "romi_bot_firmware/board_link.hpp"

#include <array>
#include <vector>
#include <atomic>
#include <chrono>
#include <memory>

namespace romi_bot_firmware
{
    using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

    class RomiBotInterface : public hardware_interface::SystemInterface
    {
    public:
        RomiBotInterface();
        virtual ~RomiBotInterface();

        virtual CallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state) override;

        virtual CallbackReturn on_deactivate(const rclcpp_lifecycle::State &previous_state) override;

        virtual CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams &params) override;

        virtual std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

        virtual std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

        virtual hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;

        virtual hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

    private:
        // The ports of the board's program, one for each thing exchanged.
        static constexpr uint16_t speed_right_port_{54000};
        static constexpr uint16_t speed_left_port_{54001};
        static constexpr uint16_t motor_right_port_{54002};
        static constexpr uint16_t motor_left_port_{54003};

        // The connections to the board's program, which listens for them.
        // They are made in on_init(), from the board_address parameter.
        std::unique_ptr<BoardLink<MotorSpeedData>> speed_right_;
        std::unique_ptr<BoardLink<MotorSpeedData>> speed_left_;
        std::unique_ptr<BoardLink<MotorCommandInterface>> motor_right_;
        std::unique_ptr<BoardLink<MotorCommandInterface>> motor_left_;

        void speed_callback(beagle_bone_interface::Wheel wheel, const MotorSpeedData & new_speed);
        void speed_link_callback(beagle_bone_interface::Wheel wheel, bool connected);

        // The board counts on from wherever it was, whoever is connected to
        // it, and says nothing of a wheel at rest. So a wheel's position here
        // follows how far the count moves, from the first record of each
        // connection on. Both are touched by that wheel's link alone.
        std::array<int, 2> last_count_{};
        std::array<bool, 2> count_known_{};

        std::vector<double> velocity_commands_;
        std::vector<double> position_states_;
        std::vector<double> velocity_states_;

        // ------------------------------------------------------------
        // ⭐ REQUIRED FOR NEW NON-BLOCKING WARM-UP LOGIC ⭐
        // ------------------------------------------------------------
        std::atomic<bool> firmware_ready_{false};
        std::chrono::steady_clock::time_point warmup_start_time_;
    };
}