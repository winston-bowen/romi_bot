cmake_minimum_required(VERSION 3.10)
project(romi_bot_controller)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  ${PROJECT_NAME}/keyboard_teleop.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
