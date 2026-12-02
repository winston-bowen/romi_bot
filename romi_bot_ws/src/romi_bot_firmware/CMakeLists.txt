cmake_minimum_required(VERSION 3.10)
project(romi_bot_firmware)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Werror)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(sensor_msgs REQUIRED)

# include/motorinterface: the message formats shared with the program on the
# BeagleBone Blue (its motorinterface headers), copied here; keep them in step
set(INCLUDE_DIRECTORIES include include/romi_bot_firmware include/motorinterface)

# the ros2_control hardware interface: the real wheels, through the board's program
add_library(${PROJECT_NAME} SHARED src/romi_bot_interface.cpp)
target_include_directories(${PROJECT_NAME} PRIVATE ${INCLUDE_DIRECTORIES})
ament_target_dependencies(${PROJECT_NAME} hardware_interface pluginlib rclcpp rclcpp_lifecycle)
pluginlib_export_plugin_description_file(hardware_interface romi_bot_firmware.xml)

# the board's IMU on imu/out
add_executable(beagle_bone_blue_imu_publisher src/beagle_bone_blue_imu_publisher.cpp)
target_include_directories(beagle_bone_blue_imu_publisher PRIVATE ${INCLUDE_DIRECTORIES})
ament_target_dependencies(beagle_bone_blue_imu_publisher rclcpp sensor_msgs)

install(TARGETS ${PROJECT_NAME} DESTINATION lib)
install(TARGETS beagle_bone_blue_imu_publisher RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle)
ament_package()
