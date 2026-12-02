#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include "IMUData.hpp"
#include "romi_bot_firmware/board_link.hpp"


using namespace std::chrono_literals;



class BeagleBoneBlueImuPublisher final : public rclcpp::Node
{
public:
    BeagleBoneBlueImuPublisher(): Node{"bbb_imu_publisher"}
    {
        pub_imu_ = create_publisher<sensor_msgs::msg::Imu>("imu/out", 10);

        // The board's program listens; this end connects to it.
        const auto board_address = declare_parameter<std::string>("board_address", "192.168.6.2");
        imu_link_ = std::make_unique<romi_bot_firmware::BoardLink<IMUData>>(
            board_address, imu_port_,
            [this](const IMUData & data) { imu_callback(data); },
            [this](bool connected)
            {
                if (connected)
                {
                    RCLCPP_INFO(get_logger(), "The board is sending imu data");
                }
                else
                {
                    RCLCPP_WARN(get_logger(), "No connection to the board for imu data");
                }
            });
        if (!imu_link_->start())
        {
            throw std::invalid_argument("board_address '" + board_address + "' is not an IPv4 address");
        }

        RCLCPP_INFO(get_logger(), "publishing imu data as it arrives from the board at %s", board_address.c_str());
    }

    ~BeagleBoneBlueImuPublisher() override
    {
        // The link's thread publishes, so it ends before the publisher goes.
        imu_link_.reset();
    }

private:
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;
    
    static constexpr uint16_t imu_port_{54004};
    std::unique_ptr<romi_bot_firmware::BoardLink<IMUData>> imu_link_;

    void imu_callback(const IMUData &newData) const
    {
        auto message{sensor_msgs::msg::Imu()};
        message.header.stamp = get_clock()->now();
        message.header.frame_id = "imu_link_ekf";

        // The BeagleBone stream contains acceleration and angular velocity,
        // but no absolute orientation estimate.
        message.orientation_covariance[0] = -1.0;
        message.linear_acceleration.x = newData.accel_x;
        message.linear_acceleration.y = newData.accel_y;
        message.linear_acceleration.z = newData.accel_z;
        message.angular_velocity.x = newData.rot_x;
        message.angular_velocity.y = newData.rot_y;
        message.angular_velocity.z = newData.rot_z;

        pub_imu_->publish(message);

        /*RCLCPP_INFO(get_logger(), "IMU Data - Accel: [%.2f, %.2f, %.2f] m/s², Gyro: [%.2f, %.2f, %.2f] rad/s",
                     message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z,
                     message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z);*/
    }

};


int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto node{std::make_shared<BeagleBoneBlueImuPublisher>()};
    rclcpp::spin(node);
    rclcpp::shutdown();
    
    return 0;
}