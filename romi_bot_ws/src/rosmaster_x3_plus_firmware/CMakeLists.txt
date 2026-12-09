cmake_minimum_required(VERSION 3.10)
project(rosmaster_x3_plus_firmware)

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
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# The X3 Plus's ros2_control hardware, talking to the program on its Yahboom
# driver board over the board's USB serial port.
add_library(${PROJECT_NAME} SHARED src/board_link.cpp src/rosmaster_x3_plus_interface.cpp)
target_include_directories(${PROJECT_NAME} PRIVATE include)
ament_target_dependencies(${PROJECT_NAME} hardware_interface pluginlib rclcpp rclcpp_lifecycle std_msgs sensor_msgs)
pluginlib_export_plugin_description_file(hardware_interface rosmaster_x3_plus_firmware.xml)

# Spoken alerts on Yahboom's voice module.
add_library(voice_alerts_core STATIC src/voice_module.cpp src/battery_low_announcer.cpp)
target_include_directories(voice_alerts_core PUBLIC include)
add_executable(voice_alerts src/voice_alerts.cpp src/voice_alerts_main.cpp)
target_link_libraries(voice_alerts voice_alerts_core)
ament_target_dependencies(voice_alerts rclcpp std_msgs)

install(TARGETS ${PROJECT_NAME} DESTINATION lib)
install(TARGETS voice_alerts DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/voice_phrase_map.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_battery_low_announcer test/test_battery_low_announcer.cpp)
  target_link_libraries(test_battery_low_announcer voice_alerts_core)
endif()

ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle)
ament_package()
