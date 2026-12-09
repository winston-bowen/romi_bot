cmake_minimum_required(VERSION 3.10)
project(romi_bot_navigation)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Werror)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# A few points of the X3 Plus's depth image for nav2's costmap, without the
# robot and its payload.
add_library(depth_obstacles_core STATIC
  src/geometry.cpp src/depth_points.cpp src/outside_robot.cpp src/depth_obstacle_filter.cpp)
target_include_directories(depth_obstacles_core PUBLIC include)
add_executable(depth_obstacles
  src/tf_transform_source.cpp src/depth_obstacles.cpp src/depth_obstacles_main.cpp)
target_link_libraries(depth_obstacles depth_obstacles_core)
ament_target_dependencies(depth_obstacles rclcpp sensor_msgs tf2 tf2_ros)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)
install(TARGETS depth_obstacles DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_depth_points test/test_depth_points.cpp)
  target_link_libraries(test_depth_points depth_obstacles_core)
  ament_add_gtest(test_outside_robot test/test_outside_robot.cpp)
  target_link_libraries(test_outside_robot depth_obstacles_core)
  ament_add_gtest(test_depth_obstacle_filter test/test_depth_obstacle_filter.cpp)
  target_link_libraries(test_depth_obstacle_filter depth_obstacles_core)
endif()

ament_package()
