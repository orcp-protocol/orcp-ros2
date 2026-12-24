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

# The ORCP C++ client. Plain CMake, installed outside the ROS index — see
# scripts/install_orcp_cpp.sh at the repo root.
#
# ⚠️ Looked up QUIET, and a miss SKIPS this package rather than failing it.
#
# orcp-cpp is not a ROS package and is not on rosdep, so a plain `git clone` of
# this workspace plus `colcon build` cannot satisfy it on its own. With a
# REQUIRED lookup that turned the workspace's own documented `colcon build` into
# a non-zero exit for EVERYONE — including people who only want the Python node
# in src/orcp_ros2, which does not depend on this package at all. The CMake
# error they got named a missing config file, not a library.
#
# It IS obtainable now (public since 2026-12-18, and the Dockerfile builds it
# into the image), so the message below can tell people where to get it. The
# skip is kept all the same: the Python node still must not be collateral
# damage from a missing C++ dependency.
#
# ⚠️ The cost of skipping is that a missing dependency no longer stops the
# build, so the warning below is the only thing standing between a user and a
# silently absent plugin. Keep it at WARNING: that puts it on stderr, which
# colcon surfaces as "1 package had stderr output" in the summary.
option(ORCP_REQUIRE_CPP
  "Fail the build when orcp-cpp is missing, instead of skipping this package" OFF)

# ⚠️ A VERSION, not a bare find_package. write() calls wheel_async(), added in
# orcp-cpp 0.2.0; against 0.1.0 this package fails with "no member named
# 'wheel_async'", which names the symptom and not the problem. Asking for the
# version here turns that into a message that says what to do.
find_package(orcp 0.2 QUIET)

if(NOT orcp_FOUND)
  set(_orcp_missing_msg
    "the ORCP C++ client (orcp-cpp) 0.2 or newer was not found.\n"
    "If orcp-cpp IS installed, it is too old: this package needs wheel_async(), "
    "which arrived in 0.2.0. Rebuild and reinstall it from source.\n"
    "Nothing in this package is built or installed, so the ros2_control hardware "
    "interface will NOT be available. The Python node in src/orcp_ros2 does not "
    "depend on this package and is unaffected.\n"
    "To build this package, install orcp-cpp where find_package(orcp) can see it, "
    "then build again:\n"
    "    git clone --branch v0.2.0 https://github.com/orcp-protocol/orcp-cpp.git\n"
    "    scripts/install_orcp_cpp.sh ./orcp-cpp\n"
    "To make a missing orcp-cpp a hard error instead, as CI should: "
    "-DORCP_REQUIRE_CPP=ON")

  if(ORCP_REQUIRE_CPP)
    message(FATAL_ERROR "orcp_ros2_control: " ${_orcp_missing_msg})
  endif()

  message(WARNING "orcp_ros2_control SKIPPED: " ${_orcp_missing_msg})

  # Still register as an ament package, so the workspace stays consistent and
  # colcon reports a clean finish rather than a crash in its own tooling.
  ament_package()
  return()
endif()

find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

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

# Demo tooling. Installed WITHOUT the .py suffix so it is `ros2 run
# orcp_ros2_control drive_square`, matching how every other ROS 2 executable is
# invoked — the suffix is a detail of how it happens to be written.
#
# This is Python in an ament_cmake package, which is unusual but deliberate: the
# demo needs rclpy and nothing else in this package does, so making the package
# ament_python to suit one script would mean the C++ plugin could not live here.
install(
  PROGRAMS scripts/drive_square.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME drive_square)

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
