cmake_minimum_required(VERSION 3.16)

project(xunjing_spatial_map VERSION 0.1.0 LANGUAGES CXX)

# Xunjing spatial-map engine (task-22):
#   incremental ikd-Tree map + voxel dedup / kNN benchmark
#   multi-plane RANSAC + 3D line RANSAC
#   gravity / known-height / known-grid-cell anchoring
#   2D occupancy grid + 8-connected A* with optional LOS smoothing
#   host demo + benchmark + unit/integration tests
#
# Header-only core: include/xunjing/spatial/*.hpp
# Compiled core:    src/{geometry,anchor,occupancy_grid,planner}.cpp
# Android JNI:      android/ (see android/README_ANDROID_INTEGRATION.md)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(XUNJING_SPATIAL_BUILD_TOOLS "Build spatial_demo / bench_ikd / tests" ON)
option(XUNJING_SPATIAL_ENABLE_SANITIZERS "Enable ASan+UBSan for spatial_map tests" OFF)

set(XUNJING_SPATIAL_REAL_MAP
    "${CMAKE_CURRENT_SOURCE_DIR}/../../android/artifacts/v2.1.0-api29-validation/device-run/mono_maps/map_20261228_081518/map.json"
    CACHE FILEPATH "Real v2.1 mono map.json used by tests/demo (optional for library build)")

# ---- Eigen3 (header-only) ---------------------------------------------------
find_package(Eigen3 3.3 QUIET NO_MODULE)
if(TARGET Eigen3::Eigen)
  set(XUNJING_SPATIAL_EIGEN_TARGET Eigen3::Eigen)
else()
  find_path(XUNJING_SPATIAL_EIGEN_INCLUDE_DIR
    NAMES Eigen/Core
    PATHS /usr/include/eigen3 /usr/local/include/eigen3
    REQUIRED)
  add_library(xunjing_spatial_eigen INTERFACE)
  target_include_directories(xunjing_spatial_eigen SYSTEM INTERFACE ${XUNJING_SPATIAL_EIGEN_INCLUDE_DIR})
  set(XUNJING_SPATIAL_EIGEN_TARGET xunjing_spatial_eigen)
endif()

add_library(xunjing_spatial_map STATIC
  src/geometry.cpp
  src/anchor.cpp
  src/occupancy_grid.cpp
  src/planner.cpp)
add_library(xunjing::spatial_map ALIAS xunjing_spatial_map)
target_include_directories(xunjing_spatial_map PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(xunjing_spatial_map PUBLIC ${XUNJING_SPATIAL_EIGEN_TARGET})
target_compile_features(xunjing_spatial_map PUBLIC cxx_std_17)
if(MSVC)
  target_compile_options(xunjing_spatial_map PRIVATE /W4 /permissive-)
else()
  target_compile_options(xunjing_spatial_map PRIVATE -Wall -Wextra -Wpedantic)
endif()
set_target_properties(xunjing_spatial_map PROPERTIES POSITION_INDEPENDENT_CODE ON)

if(XUNJING_SPATIAL_BUILD_TOOLS)
  # ---- host demo (real map + synthetic scene evidence generator) -----------
  add_executable(spatial_demo tools/spatial_demo.cpp)
  target_include_directories(spatial_demo PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tools)
  target_link_libraries(spatial_demo PRIVATE xunjing::spatial_map)
  target_compile_options(spatial_demo PRIVATE -Wall -Wextra -Wpedantic)
  if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 10.0)
    target_link_libraries(spatial_demo PRIVATE stdc++fs)
  endif()

  # ---- ikd-tree / brute-force benchmark ------------------------------------
  add_executable(bench_ikd tools/bench_ikd.cpp)
  target_include_directories(bench_ikd PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tools)
  target_link_libraries(bench_ikd PRIVATE xunjing::spatial_map)
  target_compile_options(bench_ikd PRIVATE -Wall -Wextra -Wpedantic)
  if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 10.0)
    target_link_libraries(bench_ikd PRIVATE stdc++fs)
  endif()

  # ---- unit / integration tests --------------------------------------------
  enable_testing()
  add_executable(test_spatial_map tests/test_spatial_map.cpp)
  target_include_directories(test_spatial_map PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tools)
  target_link_libraries(test_spatial_map PRIVATE xunjing::spatial_map)
  target_compile_definitions(test_spatial_map PRIVATE
    XUNJING_REAL_MAP_JSON="${XUNJING_SPATIAL_REAL_MAP}")
  target_compile_options(test_spatial_map PRIVATE -Wall -Wextra -Wpedantic)
  if(XUNJING_SPATIAL_ENABLE_SANITIZERS AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_spatial_map PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
    target_link_options(test_spatial_map PRIVATE -fsanitize=address,undefined)
  endif()
  add_test(NAME spatial_map_tests COMMAND test_spatial_map)
  set_tests_properties(spatial_map_tests PROPERTIES TIMEOUT 300)
endif()
