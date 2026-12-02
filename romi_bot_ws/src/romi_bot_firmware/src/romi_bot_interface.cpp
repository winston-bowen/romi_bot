#include "romi_bot_firmware/romi_bot_interface.hpp"
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <chrono>
#include <atomic>

// ------------------------------------------------------------
// CONFIGURATION
// ------------------------------------------------------------
// Warm-up duration before motors are allowed to move
static constexpr double WARMUP_TIME_SEC = 15.0;

namespace romi_bot_firmware
{
RomiBotInterface::RomiBotInterface()
{
    RCLCPP_INFO(rclcpp::get_logger("RomiBotInterface"), "RomiBotInterface Constructor Called");
}

RomiBotInterface::~RomiBotInterface()
{
    RCLCPP_INFO(rclcpp::get_logger("RomiBotInterface"), "RomiBotInterface Destructor Called");
    // The links' threads write the states, so they end before those go.
    motor_left_.reset();
    motor_right_.reset();
    speed_left_.reset();
    speed_right_.reset();
}

// A wheel's speed and count, as they arrive on its link's thread.
void RomiBotInterface::speed_callback(beagle_bone_interface::Wheel wheel, const MotorSpeedData & new_speed)
{
    const auto index = static_cast<uint8_t>(wheel);
    velocity_states_[index] = new_speed.mSpeedRadiansPerSecond;
    if (count_known_[index])
    {
        position_states_[index] +=
            (static_cast<double>(new_speed.mEncoderCount - last_count_[index]) / 1435.0) * 2.0 * M_PI;
    }
    last_count_[index] = new_speed.mEncoderCount;
    count_known_[index] = true;
}

void RomiBotInterface::speed_link_callback(beagle_bone_interface::Wheel wheel, bool connected)
{
    const auto index = static_cast<uint8_t>(wheel);
    const char * const name = wheel == beagle_bone_interface::Wheel::RIGHT ? "right" : "left";
    // The count of the next connection is counted from afresh: the board's
    // program may have been started again meanwhile.
    count_known_[index] = false;
    if (connected)
    {
        RCLCPP_INFO(rclcpp::get_logger("RomiBotInterface"), "The board is reporting the %s wheel's speed", name);
    }
    else
    {
        // A speed that is no longer coming in is not one to go on believing.
        velocity_states_[index] = 0.0;
        RCLCPP_WARN(rclcpp::get_logger("RomiBotInterface"), "No connection to the board for the %s wheel's speed", name);
    }
}


// ------------------------------------------------------------
// INITIALIZATION (runs once when hardware is created)
// ------------------------------------------------------------
CallbackReturn RomiBotInterface::on_init(const hardware_interface::HardwareComponentInterfaceParams & params)
{
    const hardware_interface::HardwareInfo & hardware_info = params.hardware_info;
    RCLCPP_INFO(rclcpp::get_logger("RomiBotInterface"), "RomiBotInterface::on_init()");
       RCLCPP_INFO(rclcpp::get_logger("RomiBotInterface"), "RomiBotInterface::on_init(const hardware_interface::HardwareComponentInterfaceParams & params)");
                                                            //  "hardware_info.original_xml: ", hardware_info.original_xml, "\n"
        RCLCPP_INFO(rclcpp::get_logger("RomiBotInterface"), ("hardware_info.name: " + hardware_info.name + "\n" + 
                                                             "hardware_info.hardware_class_type: " + hardware_info.hardware_plugin_name + "\n").c_str());
        for(auto param: hardware_info.hardware_parameters)
        {
            RCLCPP_INFO(rclcpp::get_logger("RomiBotInterface"), ("Param: " + param.first + " = " + param.second).c_str());
        }
        for(auto joint: hardware_info.joints)
        {
            RCLCPP_INFO(rclcpp::get_logger("RomiBotInterface"), ("Joint: " + joint.name + joint.type).c_str());
            for(auto interface: joint.state_interfaces)
            {
                RCLCPP_INFO(rclcpp::get_logger("RomiBotInterface"), (std::string("Joint Interface: ") + 
                                                                     "interface.name: " + interface.name + 
                                                                     "interface.min: " + interface.min + 
                                                                     "interface.max: " + interface.max + 
                                                                     "interface.data_type: " + interface.data_type + 
                                                                     "interface.size: " + std::to_string(interface.size) 
                                                                     ).c_str());
            }
        }

        for(auto transmission: hardware_info.transmissions)
        {
            RCLCPP_INFO(rclcpp::get_logger("RomiBotInterface"), ("Transmission: " + transmission.name + transmission.type).c_str());
            for(auto actuator: transmission.actuators)
            {
                RCLCPP_INFO(rclcpp::get_logger("RomiBotInterface"), (std::string("Transmission Actuator: ") + 
                                                                     "actuator.name: " + actuator.name + 
                                                                     "actuator.role: " + actuator.role 
                                                                     ).c_str());
                for(auto actuator_command: actuator.command_interfaces)
                {
                    RCLCPP_INFO(rclcpp::get_logger("RomiBotInterface"), (std::string("Transmission Actuator: ") + 
                                                                     "actuator_command: " + actuator_command
                                                                     ).c_str());
                }
                for(auto actuator_state_interface: actuator.state_interfaces)
                {
                    RCLCPP_INFO(rclcpp::get_logger("RomiBotInterface"), (std::string("Transmission Actuator: ") + 
                                                                     "actuator_state_interface: " + actuator_state_interface
                                                                     ).c_str());
                }                                                                                                                                          
            }
        }
        
        RCLCPP_INFO(rclcpp::get_logger("RomiBotInterface"), "Initing hardware interface!");

    // Standard ros2_control init
    auto result = hardware_interface::SystemInterface::on_init(params);
    if (result != CallbackReturn::SUCCESS)
    {
        return result;
    }

    RCLCPP_INFO(rclcpp::get_logger("RomiBotInterface"), "Initializing commands!!");
    auto size{info_.joints.size()};
    RCLCPP_INFO(rclcpp::get_logger("RomiBotInterface"), ("Number of joints: " + std::to_string(size)).c_str());

    // Pre-size vectors, before the links start to fill them.
    velocity_commands_.assign(info_.joints.size(), 0.0);
    position_states_.assign(info_.joints.size(), 0.0);
    velocity_states_.assign(info_.joints.size(), 0.0);

    // The board's program listens; this end connects to it, and keeps trying
    // for as long as the board is not there or is busy with another commander.
    const auto board_address = info_.hardware_parameters.find("board_address");
    if (board_address == info_.hardware_parameters.end())
    {
        RCLCPP_FATAL(rclcpp::get_logger("RomiBotInterface"), "No board_address parameter: where the BeagleBone Blue is has not been said");
        return CallbackReturn::FAILURE;
    }
    const std::string & address = board_address->second;
    RCLCPP_INFO(rclcpp::get_logger("RomiBotInterface"), "Connecting to the board's program at %s", address.c_str());

    using beagle_bone_interface::Wheel;
    speed_right_ = std::make_unique<BoardLink<MotorSpeedData>>(
        address, speed_right_port_,
        [this](const MotorSpeedData & speed) { speed_callback(Wheel::RIGHT, speed); },
        [this](bool connected) { speed_link_callback(Wheel::RIGHT, connected); });
    speed_left_ = std::make_unique<BoardLink<MotorSpeedData>>(
        address, speed_left_port_,
        [this](const MotorSpeedData & speed) { speed_callback(Wheel::LEFT, speed); },
        [this](bool connected) { speed_link_callback(Wheel::LEFT, connected); });
    motor_right_ = std::make_unique<BoardLink<MotorCommandInterface>>(address, motor_right_port_);
    motor_left_ = std::make_unique<BoardLink<MotorCommandInterface>>(address, motor_left_port_);

    if (!speed_right_->start() || !speed_left_->start() || !motor_right_->start() || !motor_left_->start())
    {
        RCLCPP_FATAL(rclcpp::get_logger("RomiBotInterface"), "board_address '%s' is not an IPv4 address", address.c_str());
        return CallbackReturn::FAILURE;
    }

    return CallbackReturn::SUCCESS;
}


// ------------------------------------------------------------
// ACTIVATION (MUST NOT BLOCK)
// ------------------------------------------------------------
CallbackReturn RomiBotInterface::on_activate(const rclcpp_lifecycle::State &previous_state)
{
    RCLCPP_INFO_STREAM(rclcpp::get_logger("RomiBotInterface"), "RomiBotInterface::on_activate(const rclcpp_lifecycle::State &previous_state: " + std::to_string(previous_state.id()) + ")");
    RCLCPP_INFO(rclcpp::get_logger("RomiBotInterface"), "RomiBotInterface::on_activate()");

    // Reset states & commands
    std::fill(velocity_commands_.begin(), velocity_commands_.end(), 0.0);
    std::fill(position_states_.begin(), position_states_.end(), 0.0);
    std::fill(velocity_states_.begin(), velocity_states_.end(), 0.0);

    // Mark warm-up start
    firmware_ready_.store(false);
    warmup_start_time_ = std::chrono::steady_clock::now();

    RCLCPP_INFO(rclcpp::get_logger("RomiBotInterface"), "Hardware activated — entering warm-up phase (%.1f sec)", WARMUP_TIME_SEC);
    return CallbackReturn::SUCCESS;
    
}


// ------------------------------------------------------------
// DEACTIVATION
// ------------------------------------------------------------
CallbackReturn RomiBotInterface::on_deactivate(const rclcpp_lifecycle::State &)
{
    RCLCPP_INFO(rclcpp::get_logger("RomiBotInterface"), "RomiBotInterface::on_deactivate()");
    firmware_ready_.store(false);
    return CallbackReturn::SUCCESS;
}


// ------------------------------------------------------------
// STATE INTERFACES
// ------------------------------------------------------------
std::vector<hardware_interface::StateInterface> RomiBotInterface::export_state_interfaces()
{
    RCLCPP_INFO(rclcpp::get_logger("RomiBotInterface"), "Starting: RomiBotInterface::export_state_interfaces()");
    std::vector<hardware_interface::StateInterface> state_interfaces{};
    auto size{info_.joints.size()};
    RCLCPP_INFO(rclcpp::get_logger("RomiBotInterface"), ("Number of joints: " + std::to_string(size)).c_str());
    for(size_t i = 0; i < size; i++)
    {
        state_interfaces.emplace_back(
            hardware_interface::StateInterface(info_.joints[i].name,
            hardware_interface::HW_IF_POSITION,
            &position_states_[i]
            )
        );
        state_interfaces.emplace_back(
            hardware_interface::StateInterface(info_.joints[i].name,
            hardware_interface::HW_IF_VELOCITY,
            &velocity_states_[i]
            )
        );
    }
            RCLCPP_INFO(rclcpp::get_logger("RomiBotInterface"), "Completing: RomiBotInterface::export_state_interfaces()");

    return state_interfaces;
}


// ------------------------------------------------------------
// COMMAND INTERFACES
// ------------------------------------------------------------
std::vector<hardware_interface::CommandInterface> RomiBotInterface::export_command_interfaces()
{
    RCLCPP_INFO(rclcpp::get_logger("RomiBotInterface"), "Starting: RomiBotInterface::export_command_interfaces()");
    std::vector<hardware_interface::CommandInterface> command_interfaces{};
    auto size{info_.joints.size()};
    for(size_t i = 0; i < size; i++)
    {
        command_interfaces.emplace_back(
            hardware_interface::CommandInterface(info_.joints[i].name,
            hardware_interface::HW_IF_VELOCITY,
            &velocity_commands_[i]
            )
        );
    }

    RCLCPP_INFO(rclcpp::get_logger("RomiBotInterface"), "Completing: RomiBotInterface::export_command_interfaces()");
    return command_interfaces;
}


// ------------------------------------------------------------
// READ — receives feedback from firmware
// ------------------------------------------------------------
hardware_interface::return_type RomiBotInterface::read(
    const rclcpp::Time &, const rclcpp::Duration &)
{
    // TODO: Fill position_states_ and velocity_states_ from EncoderLeft/Right
    return hardware_interface::return_type::OK;
}


// ------------------------------------------------------------
// WRITE — sends motor commands
// (REALTIME — MUST BE VERY FAST)
// ------------------------------------------------------------
hardware_interface::return_type RomiBotInterface::write(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
    // Warm-up logic WITHOUT blocking the control loop
    if (!firmware_ready_.load())
    {
        auto elapsed = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - warmup_start_time_
        ).count();

        if (elapsed >= WARMUP_TIME_SEC)
        {
            firmware_ready_.store(true);
            RCLCPP_INFO(rclcpp::get_logger("RomiBotInterface"), "Robot initialization warm-up complete — motors enabled");
        }

        // During warm-up, hold motors still — no logging (avoid CPU spikes)
        return hardware_interface::return_type::OK;
    }

    // Normal motor command operation
    try
    {
        const double right = velocity_commands_[static_cast<uint8_t>(beagle_bone_interface::Wheel::RIGHT)];
        const double left  = velocity_commands_[static_cast<uint8_t>(beagle_bone_interface::Wheel::LEFT)];

        MotorCommandInterface cmdRight;
        MotorCommandInterface cmdLeft;

        cmdRight.command = MotorCommandInterface::MotorMode::DriveRps;
        cmdLeft.command  = MotorCommandInterface::MotorMode::DriveRps;

        cmdRight.driveValue = right;
        cmdLeft.driveValue  = left;

        // A wheel is commanded only while its speed is coming in. The board
        // holds a wheel at the speed commanded by what it measures, and
        // measures nothing while nobody takes the measurements; a wheel left
        // without commands it brakes after half a second.
        if (speed_right_->is_connected())
        {
            motor_right_->send(cmdRight);
        }
        if (speed_left_->is_connected())
        {
            motor_left_->send(cmdLeft);
        }
    }
    catch (const std::exception &e)
    {
        RCLCPP_FATAL_STREAM(rclcpp::get_logger("RomiBotInterface"),
                            "Motor control error: " << e.what());
        return hardware_interface::return_type::ERROR;
    }

    return hardware_interface::return_type::OK;
}

} // namespace romi_bot_firmware


// REQUIRED for ros2_control plugin system
PLUGINLIB_EXPORT_CLASS(romi_bot_firmware::RomiBotInterface, hardware_interface::SystemInterface)
