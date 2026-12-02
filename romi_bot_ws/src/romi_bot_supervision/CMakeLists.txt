cmake_minimum_required(VERSION 3.10)
project(romi_bot_supervision)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

# the delivery app's bridge and page live in the demo folder at the repository root
set(REMOTE_SUPERVISOR_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../../remote_supervisor)

install(PROGRAMS
  ${PROJECT_NAME}/supervisor.py
  ${REMOTE_SUPERVISOR_DIR}/bridge.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES
  ${REMOTE_SUPERVISOR_DIR}/index.html
  DESTINATION share/${PROJECT_NAME}/web
)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
