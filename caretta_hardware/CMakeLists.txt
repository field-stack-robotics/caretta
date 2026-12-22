cmake_minimum_required(VERSION 3.8)
project(caretta_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBSERIAL REQUIRED libserial)

# The hardware interface is a shared library that controller_manager loads as a plugin
add_library(caretta_hardware SHARED src/caretta_system.cpp)
target_compile_features(caretta_hardware PUBLIC cxx_std_17)
target_include_directories(caretta_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${LIBSERIAL_INCLUDE_DIRS})
target_link_libraries(caretta_hardware ${LIBSERIAL_LIBRARIES})
ament_target_dependencies(caretta_hardware
  hardware_interface pluginlib rclcpp rclcpp_lifecycle realtime_tools sensor_msgs)

# Tell pluginlib which class this library provides (see caretta_hardware.xml)
pluginlib_export_plugin_description_file(hardware_interface caretta_hardware.xml)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS caretta_hardware
  EXPORT export_caretta_hardware
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_targets(export_caretta_hardware HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle realtime_tools sensor_msgs)
ament_package()
