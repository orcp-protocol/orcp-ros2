cmake_minimum_required(VERSION 3.16)
project(orcp_ros2_control VERSION 0.1.0 LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  # 17, to match orcp-cpp and the rest of the ROS 2 Jazzy build.
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wconversion -Wshadow)
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

# The ORCP C++ client. Plain CMake, installed outside the ROS index — see
# scripts/install_orcp_cpp.sh at the repo root.
find_package(orcp REQUIRED)

add_library(orcp_ros2_control SHARED src/orcp_system.cpp)
target_compile_features(orcp_ros2_control PUBLIC cxx_std_17)
target_include_directories(orcp_ros2_control PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/orcp_ros2_control>)
target_link_libraries(orcp_ros2_control PUBLIC orcp::orcp)
ament_target_dependencies(orcp_ros2_control PUBLIC
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle)

pluginlib_export_plugin_description_file(hardware_interface orcp_ros2_control.xml)

install(
  DIRECTORY include/
  DESTINATION include/orcp_ros2_control)

install(
  TARGETS orcp_ros2_control
  EXPORT export_orcp_ros2_control
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(
  DIRECTORY urdf config launch
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # The count unwrapper is the one piece with arithmetic worth testing on its
  # own: it has to serve a device that wraps at 2^31 and one that never wraps,
  # and it has to drop the delta across a discontinuity rather than report it.
  ament_add_gtest(test_count_unwrapper test/test_count_unwrapper.cpp src/orcp_system.cpp)
  if(TARGET test_count_unwrapper)
    target_include_directories(test_count_unwrapper PRIVATE include)
    target_link_libraries(test_count_unwrapper orcp::orcp)
    ament_target_dependencies(test_count_unwrapper
      hardware_interface pluginlib rclcpp rclcpp_lifecycle)
  endif()
endif()

ament_export_include_directories(include)
ament_export_libraries(orcp_ros2_control)
ament_export_targets(export_orcp_ros2_control HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle)

ament_package()
