cmake_minimum_required(VERSION 3.16)

project(xunjing_stereo_inertial_iekf VERSION 0.1.0 LANGUAGES CXX)

# Day-1 C++ research core (header-only):
#   include/xunjing/slam/types.hpp
#   include/xunjing/slam/math/so3.hpp
#   include/xunjing/slam/imu/imu_propagation.hpp
#   include/xunjing/slam/map/ikd_tree.hpp
#
# This file currently defines only the shared core and its Day-1 test binary.
# Later estimator / vision / app targets can link `xunjing::slam_core`.

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(XUNJING_BUILD_DAY1_TESTS "Build the Day-1 math/IMU/ikd-tree test executable" ON)
option(XUNJING_ENABLE_SANITIZERS "Enable AddressSanitizer + UBSan for test_day1" OFF)

add_library(xunjing_slam_core INTERFACE)
add_library(xunjing::slam_core ALIAS xunjing_slam_core)
target_include_directories(xunjing_slam_core INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(xunjing_slam_core INTERFACE cxx_std_17)

# Eigen 3 (header-only).  Prefer the CMake package when available, otherwise
# fall back to locating Eigen/Core on the include path (the WSL environment has
# Eigen 3.3.7 under /usr/include/eigen3).
find_package(Eigen3 3.3 QUIET NO_MODULE)
if(TARGET Eigen3::Eigen)
  target_link_libraries(xunjing_slam_core INTERFACE Eigen3::Eigen)
else()
  find_path(XUNJING_EIGEN3_INCLUDE_DIR
    NAMES Eigen/Core
    PATHS /usr/include/eigen3 /usr/local/include/eigen3
    REQUIRED
  )
  target_include_directories(xunjing_slam_core INTERFACE ${XUNJING_EIGEN3_INCLUDE_DIR})
  message(STATUS "Eigen3 package not found; using include dir ${XUNJING_EIGEN3_INCLUDE_DIR}")
endif()

if(XUNJING_BUILD_DAY1_TESTS)
  enable_testing()
  add_executable(test_day1 tests/test_day1.cpp)
  target_link_libraries(test_day1 PRIVATE xunjing::slam_core)
  if(MSVC)
    target_compile_options(test_day1 PRIVATE /W4 /permissive-)
  else()
    target_compile_options(test_day1 PRIVATE -Wall -Wextra -Wpedantic)
  endif()
  if(XUNJING_ENABLE_SANITIZERS AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_day1 PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
    target_link_options(test_day1 PRIVATE -fsanitize=address,undefined)
  endif()
  add_test(NAME day1_core COMMAND test_day1)
  set_tests_properties(day1_core PROPERTIES TIMEOUT 120)
endif()
