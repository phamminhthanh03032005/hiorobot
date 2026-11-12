cmake_minimum_required(VERSION 3.5)
project(hiorobot)

# Let VS Code use the same include paths, flags and C++ standard as the build.
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# C++17 for the real Motion hardware plugin.
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME} "srv/DashboardCommand.srv")
ament_export_dependencies(rosidl_default_runtime)

add_library(hiorobot_motion2350 SHARED src/motion2350_system.cpp src/motion_telemetry.cpp)
target_include_directories(hiorobot_motion2350 PRIVATE include)
ament_target_dependencies(hiorobot_motion2350
  hardware_interface pluginlib rclcpp rclcpp_lifecycle sensor_msgs)
target_link_libraries(hiorobot_motion2350 nlohmann_json::nlohmann_json)
pluginlib_export_plugin_description_file(hardware_interface motion2350_plugin.xml)
install(TARGETS hiorobot_motion2350 LIBRARY DESTINATION lib)

add_library(hiorobot_imu_input SHARED src/imu_yaw_input.cpp)
target_include_directories(hiorobot_imu_input PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(hiorobot_imu_input rclcpp sensor_msgs std_msgs)
add_executable(imu_yaw_input src/imu_yaw_input_main.cpp)
target_include_directories(imu_yaw_input PRIVATE include)
ament_target_dependencies(imu_yaw_input rclcpp sensor_msgs std_msgs)
target_link_libraries(imu_yaw_input hiorobot_imu_input)
install(TARGETS hiorobot_imu_input LIBRARY DESTINATION lib)
install(TARGETS imu_yaw_input DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/dashboard_server.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/drive_lease.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

install(
  DIRECTORY config description launch worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
