cmake_minimum_required(VERSION 3.10)
project(rosmaster_x3_plus_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config meshes models urdf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
