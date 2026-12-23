cmake_minimum_required(VERSION 3.8)
project(amr_navigation)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/record_route.py scripts/run_route.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
