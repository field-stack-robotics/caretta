cmake_minimum_required(VERSION 3.8)
project(caretta_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/scan_resampler.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
