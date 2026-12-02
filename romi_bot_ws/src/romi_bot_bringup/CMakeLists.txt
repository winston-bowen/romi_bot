cmake_minimum_required(VERSION 3.10)
project(romi_bot_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

# Cyclone DDS for everything started from this workspace (env-hooks/romi_bot_rmw.*)
ament_environment_hooks(
  "${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/romi_bot_rmw.dsv.in"
  "${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/romi_bot_rmw.sh.in"
)

ament_package()
