cmake_minimum_required(VERSION 3.10)
project(rosmaster_x3_plus_moveit_config)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Werror)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS aruco calib3d core)

# The center of a top-tagged parcel from the wrist camera: its AprilTag, confirmed by the depth
# camera.
add_library(parcel_detector_core STATIC
  src/aruco_marker_detector.cpp src/cube_locator.cpp src/depth_check.cpp)
target_include_directories(parcel_detector_core PUBLIC include)
target_link_libraries(parcel_detector_core PUBLIC ${OpenCV_LIBS})
add_executable(parcel_detector src/parcel_detector.cpp src/parcel_detector_main.cpp)
target_link_libraries(parcel_detector parcel_detector_core)
ament_target_dependencies(parcel_detector
  rclcpp cv_bridge geometry_msgs message_filters sensor_msgs tf2 tf2_geometry_msgs tf2_ros)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)
install(TARGETS parcel_detector DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/parcel_manipulator.py scripts/arm_rest.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_cube_locator test/test_cube_locator.cpp)
  target_link_libraries(test_cube_locator parcel_detector_core)
  ament_add_gtest(test_depth_check test/test_depth_check.cpp)
  target_link_libraries(test_depth_check parcel_detector_core)
  ament_add_gtest(test_aruco_marker_detector test/test_aruco_marker_detector.cpp)
  target_link_libraries(test_aruco_marker_detector parcel_detector_core)
endif()

ament_package()
