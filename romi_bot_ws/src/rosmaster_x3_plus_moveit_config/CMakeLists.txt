cmake_minimum_required(VERSION 3.10)
project(rosmaster_x3_plus_moveit_config)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/parcel_manipulator.py scripts/parcel_detector.py scripts/arm_rest.py DESTINATION lib/${PROJECT_NAME})

ament_package()
