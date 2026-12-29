cmake_minimum_required(VERSION 3.16)
project(xunjing_mono_vo LANGUAGES CXX)

# task-15: self-developed pure monocular, IMU-free feature-reprojection VO.
# Host build / benchmark.  Android team copies:
#   include/mono_vo_engine.h + src/mono_vo_engine.cpp
# and links OpenCV core/imgproc/calib3d/video (imgcodecs only for the CLI).

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  set(CMAKE_CXX_FLAGS_RELEASE "-O2 -DNDEBUG")
endif()

find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d video imgcodecs features2d)
message(STATUS "OpenCV ${OpenCV_VERSION}: ${OpenCV_LIBS}")

find_package(Eigen3 3.3 QUIET NO_MODULE)
set(VIO_EIGEN_TARGET "")
if(TARGET Eigen3::Eigen)
  set(VIO_EIGEN_TARGET Eigen3::Eigen)
else()
  find_path(XUNJING_EIGEN3_INCLUDE_DIR NAMES Eigen/Core PATHS /usr/include/eigen3 /usr/local/include/eigen3 REQUIRED)
endif()
message(STATUS "Eigen: ${VIO_EIGEN_TARGET} ${XUNJING_EIGEN3_INCLUDE_DIR}")

add_library(xunjing_mono_vo STATIC src/mono_vo_engine.cpp src/mono_vo_loop_closure.cpp)
target_include_directories(xunjing_mono_vo PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_include_directories(xunjing_mono_vo SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
if(VIO_EIGEN_TARGET)
  target_link_libraries(xunjing_mono_vo PUBLIC ${OpenCV_LIBS} ${VIO_EIGEN_TARGET})
else()
  target_include_directories(xunjing_mono_vo SYSTEM PRIVATE ${XUNJING_EIGEN3_INCLUDE_DIR})
  target_link_libraries(xunjing_mono_vo PUBLIC ${OpenCV_LIBS})
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(xunjing_mono_vo PRIVATE -Wall -Wextra)
endif()

add_executable(mono_vo_cli tools/mono_vo_cli.cpp)
target_include_directories(mono_vo_cli SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(mono_vo_cli PRIVATE xunjing_mono_vo ${OpenCV_LIBS})
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(mono_vo_cli PRIVATE -Wall -Wextra)
endif()

# task-53: offline C++ loop-closure post-processing CLI (reads MOEV2LOP loop DB).
add_executable(mono_vo_loopclosure_cli tools/mono_vo_loopclosure_cli.cpp)
target_include_directories(mono_vo_loopclosure_cli SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(mono_vo_loopclosure_cli PRIVATE xunjing_mono_vo ${OpenCV_LIBS})
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(mono_vo_loopclosure_cli PRIVATE -Wall -Wextra)
endif()
