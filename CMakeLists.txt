# Top-level aggregation for the split-brain robot stack.
#
# Two independent artefacts live here:
#   * stm32/  — bare-metal firmware (arm-none-eabi, no OS on the host side);
#   * app/src/ — ROS 2 packages, built with colcon, not with this file.
#
# This file therefore only aggregates what CMake can own. The ROS 2 packages are
# deliberately excluded: colcon drives them through ament, and mixing the two in
# one CMake tree produces include paths that are wrong for both.
#
#   cmake --preset release && cmake --build --preset release

cmake_minimum_required(VERSION 3.22)

project(rk3588_slam_robot VERSION 0.1.0 LANGUAGES C ASM)

if(NOT CMAKE_CROSSCOMPILING)
  message(WARNING
    "Not cross-compiling: the only CMake project here is bare-metal firmware. "
    "Use --preset release (stm32/cmake/arm-none-eabi.cmake).")
endif()

add_subdirectory(stm32)
